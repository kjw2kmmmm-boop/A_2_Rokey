"""
M0609 바닥 청소 데모용 계산 (Isaac 없이 numpy 만 사용).

main_robot.usd (Ridgeback + M0609 + 손) 의 관절 값으로. 손은 Allegro Hand (NVIDIA 에셋) 기준이고,
손의 관절·링크는 이름이 아니라 link_6 에 이어진 관절로 찾는다 (RG2 등 다른 손도 같은 방식으로 동작).
  ① 팔 정기구학(FK) · 수치 역기구학(IK)
  ② '거치대에서 액체 흡입기 꺼내기 → 앞 바닥 지그재그 청소 → 다시 넣기' 경로
  ③ 호스 모양 (몸체 안 릴에서 풀려 나오고, 팔·그리퍼를 피해 간다. 물리 없이 보이기만)
를 계산한다. 좌표는 모두 로봇 base_link 프레임 (x 앞, y 왼쪽, z 위, m).
흡입기는 헤드를 아래로 세워 보관하고, 꺼내서 청소하고 넣을 때까지 늘 세운 채로 옮긴다.
그리퍼(평행 2지, RG2 규격)가 위에서 내려와 막대 위 끝 손잡이 블록을 실제 마찰로 쥐고, 손가락 끝 턱이 블록 밑을 받친다.
빨아들인 액체는 몸체 안 탱크로 들어간다고 본다 (몸체 윗면 흡입구까지만 그린다).
Isaac 실행은 spill_physical_clean.py에서 이 모듈을 불러온다.
"""
import math
import re
from collections import deque
from dataclasses import dataclass, field
from typing import Iterable, Optional

import numpy as np

# 같은 이름으로 다시 내보낸다: plan_lib.make_pose 처럼 부르던 코드가 그대로 동작하게
from isaac_common.transform_utils import (  # noqa: F401
    axis_rotation, make_pose, quat_wxyz_to_rot, relative_pose, rot_to_quat_wxyz, rotation_vector,
)


@dataclass
class JointFrame:
    """USD PhysicsRevoluteJoint 하나 (localPos/Rot 은 각 body 프레임 기준, 각도 한계는 deg)."""

    name: str
    pos0: tuple
    rot0: tuple
    pos1: tuple = (0.0, 0.0, 0.0)
    rot1: tuple = (1.0, 0.0, 0.0, 0.0)
    axis: str = 'Z'
    lower_deg: float = -360.0
    upper_deg: float = 360.0

    def transform(self, q_rad: float) -> np.ndarray:
        """body0 → body1 변환 (PhysX 관절 정의와 같음)."""
        return (make_pose(self.pos0, self.rot0) @ axis_rotation(self.axis, q_rad)
                @ np.linalg.inv(make_pose(self.pos1, self.rot1)))


# ── 팔 모델 ────────────────────────────────────────────────
class ArmModel:
    """
    base_link 에 고정된 6축 팔.

    TCP: tcp_pose(link_6 → TCP 4x4)를 주면 그것을 쓰고, 안 주면 link_6 프레임에서 z 로 tcp_offset_m 앞 (RG2 손가락 사이).
    """

    def __init__(self, mount: np.ndarray, joints: list, tcp_offset_m: float = 0.15,
                 tcp_pose: Optional[np.ndarray] = None):
        if len(joints) != 6:
            raise ValueError(f'관절 6개가 필요합니다 (받은 수: {len(joints)})')
        self.mount = mount                 # base_link → 팔 base_link
        self.joints = joints
        self.tcp = np.array(tcp_pose, float) if tcp_pose is not None else make_pose((0.0, 0.0, tcp_offset_m))
        self.lower = np.radians([j.lower_deg for j in joints])
        self.upper = np.radians([j.upper_deg for j in joints])

    def link_frames(self, q) -> list:
        """[팔 base, link_1 .. link_6, TCP] 의 base_link 기준 4x4."""
        t = self.mount.copy()
        frames = [t]
        for joint, angle in zip(self.joints, q):
            t = t @ joint.transform(angle)
            frames.append(t)
        frames.append(t @ self.tcp)
        return frames

    def fk(self, q) -> np.ndarray:
        """TCP 4x4 (base_link 기준)."""
        return self.link_frames(q)[-1]

    def ik(self, target: np.ndarray, seed, iterations: int = 300,
           pos_tol_m: float = 5e-4, rot_tol_rad: float = 2e-3) -> tuple:
        """
        감쇠 최소제곱 수치 IK. seed 근처 해를 찾는다 (경로를 따라 이어 풀면 자세가 튀지 않는다).

        반환: (q, 위치 오차 m, 자세 오차 rad).
        """
        q = np.array(seed, float)
        damping = 0.05
        for _ in range(iterations):
            err = self._error(target, q)
            pos_err, rot_err = np.linalg.norm(err[:3]), np.linalg.norm(err[3:])
            if pos_err < pos_tol_m and rot_err < rot_tol_rad:
                break
            jac = np.zeros((6, 6))
            for i in range(6):
                dq = np.zeros(6)
                dq[i] = 1e-5
                jac[:, i] = (self._error(target, q) - self._error(target, q + dq)) / 1e-5
            step = jac.T @ np.linalg.solve(jac @ jac.T + damping ** 2 * np.eye(6), err)
            norm = np.linalg.norm(step)
            if norm > 0.3:
                step *= 0.3 / norm
            q = np.clip(q + step, self.lower, self.upper)
        err = self._error(target, q)
        return q, float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:]))

    def _error(self, target: np.ndarray, q) -> np.ndarray:
        cur = self.fk(q)
        dp = target[:3, 3] - cur[:3, 3]
        return np.concatenate([dp, rotation_vector(target[:3, :3] @ cur[:3, :3].T)])


# ── 손 (Allegro Hand 등 link_6 에 달린 손) ─────────────────
def axis_vector(name: str) -> np.ndarray:
    """'+x', '-z' 같은 축 이름 → 단위 벡터."""
    key = name.strip().lower()
    if len(key) != 2 or key[0] not in '+-' or key[1] not in 'xyz':
        raise ValueError(f"축 이름은 '+x', '-z' 처럼 씁니다 (받은 값: {name!r})")
    vec = np.zeros(3)
    vec['xyz'.index(key[1])] = 1.0 if key[0] == '+' else -1.0
    return vec


def hand_tcp_in_palm(palm_normal_axis: str, palm_width_axis: str, grasp_point_m) -> np.ndarray:
    """
    손바닥 링크 프레임에서 본 TCP (4x4). 플래너의 TCP 규칙에 맞춘다: z = 다가가는 방향, y = 쥔 손잡이 축.

    palm_normal_axis: 손바닥이 바라보는 방향 (손가락이 굽는 쪽, 물체 쪽)
    palm_width_axis: 손바닥 폭 방향 (검지 ↔ 약지). 세운 손잡이를 이 방향으로 감싸 쥔다
    grasp_point_m: 쥐었을 때 손잡이 중심이 오는 점 (손바닥 링크 프레임, m)
    """
    z = axis_vector(palm_normal_axis)
    y = axis_vector(palm_width_axis)
    if abs(float(z @ y)) > 1e-9:
        raise ValueError(f'손바닥 방향({palm_normal_axis})과 폭 방향({palm_width_axis})은 서로 수직이어야 합니다')
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([np.cross(y, z), y, z])
    pose[:3, 3] = np.asarray(grasp_point_m, float)
    return pose


def connected_bodies(body_pairs: Iterable[tuple], start: str, blocked: Iterable[str] = ()) -> set:
    """
    관절로 이어진 강체들을 start 에서부터 모은다 (start 포함, blocked 로는 넘어가지 않는다).

    body_pairs: [(body0, body1)], 방향은 보지 않는다. 손 찾기: start = link_6, blocked = 팔 강체들.
    """
    blocked = set(blocked)
    neighbors = {}
    for body0, body1 in body_pairs:
        neighbors.setdefault(body0, set()).add(body1)
        neighbors.setdefault(body1, set()).add(body0)
    found, queue = {start}, deque([start])
    while queue:
        for nxt in neighbors.get(queue.popleft(), ()):
            if nxt not in found and nxt not in blocked:
                found.add(nxt)
                queue.append(nxt)
    return found


def chain_transform(edges: Iterable[tuple], start: str, goal: str) -> Optional[np.ndarray]:
    """
    고정 관절들을 따라 start 강체 프레임에서 본 goal 강체 자세 (4x4). 이어지지 않으면 None.

    edges: [(body0, body1, body0 → body1 4x4)], 관절 방향과 반대로도 따라간다.
    """
    neighbors = {}
    for body0, body1, pose in edges:
        neighbors.setdefault(body0, []).append((body1, np.asarray(pose, float)))
        neighbors.setdefault(body1, []).append((body0, np.linalg.inv(pose)))
    found, queue = {start: np.eye(4)}, deque([start])
    while queue:
        body = queue.popleft()
        if body == goal:
            return found[body]
        for nxt, pose in neighbors.get(body, ()):
            if nxt not in found:
                found[nxt] = found[body] @ pose
                queue.append(nxt)
    return None


def hand_joint_targets(limits_deg: dict, rules: Iterable[tuple]) -> dict:
    """
    손 관절 목표 각도 {이름: deg}.

    limits_deg: {관절 이름: (하한, 상한)} deg. rules: [(정규식, deg)] 위에서부터 이름에 처음 맞는 값을 쓰고,
    맞는 규칙이 없으면 0°. 관절 한계 밖이면 한계로 자른다 (관절 이름·한계가 에셋마다 달라도 안전하게).
    """
    rules = [(re.compile(pattern), float(angle)) for pattern, angle in rules]
    targets = {}
    for name, (lower, upper) in limits_deg.items():
        angle = next((a for pattern, a in rules if pattern.fullmatch(name)), 0.0)
        targets[name] = min(max(angle, float(lower)), float(upper))
    return targets


# ── 청소 계획 ──────────────────────────────────────────────
@dataclass
class ToolGeometry:
    """
    액체 흡입기 모양. 도구 프레임: 원점 = 헤드 밑면 가운데, z = 막대 위쪽, x = 헤드 폭, y = 그리퍼 조 방향 (m).

    그리퍼가 위에서 내려와 막대 위 끝 손잡이 블록(GripBlock)을 양쪽 평평한 면으로 쥔다 (실제 마찰로 잡는다).
      - 블록 밑은 얇은 목판(GripNeck)이라 손가락 끝 턱(GripperGeometry.lip_m)이 블록 밑면 아래로 들어간다:
        들면 블록이 턱에 얹혀 무게를 모양으로 받친다 (쥐는 힘이 모자라도 빠지지 않는다)
      - 흡입기는 손 아래에 매달린 모양이라 세운 채로 옮기면 무게중심이 늘 손 바로 아래에 온다 (비트는 힘 없음)
      - 옆에서 잡을 때(손목이 바닥 가까이 내려가 팔이 몸체 모서리를 지남)보다 팔이 훨씬 높게 지나가고,
        손목을 돌려 헤드 방향을 자유롭게 바꿀 수 있다
    호스는 막대 옆 연결구(hose_port_height_m)에서 hose_cuff_axis 방향으로 나간다.
    """

    head_size_m: tuple = (0.24, 0.07, 0.035)          # 바닥 헤드 폭(x)·앞뒤(y)·높이(z)
    neck_m: tuple = (0.022, 0.035, 0.085)            # 목 반지름, 시작·끝 높이
    wand_radius_m: float = 0.016                     # 막대 반지름 (목 끝부터 마개까지)
    top_cap_m: tuple = (0.022, 0.02)                 # 막대 끝 마개 반지름, 높이
    grip_center_m: float = 0.40                      # 손잡이 블록 가운데 높이 (헤드 밑면에서) = 그리퍼가 쥐는 곳
    grip_block_m: tuple = (0.045, 0.030, 0.035)      # 손잡이 블록 x, y(조 방향 = 쥐는 폭), z
    grip_neck_m: tuple = (0.030, 0.008, 0.020)       # 블록과 마개를 잇는 목판 x, y(얇게: 손가락 턱이 지나감), z
    hose_port_height_m: float = 0.22                 # 호스 연결구 높이 (거치대 걸이 아래)
    hose_cuff_m: tuple = (0.019, 0.06)               # 연결구 관 반지름, 길이 (막대 옆에서 바깥으로)
    # 연결구가 나가는 방향 (도구 프레임 '+x' '-x' '+y' '-y'). '-x' 는 거치대·청소 때 몸체 쪽을 향해 호스가 짧고 팔과 떨어진다
    hose_cuff_axis: str = '-x'
    # 부품 무리별 질량 (kg). 헤드는 속이 빈 플라스틱, 막대는 알루미늄 관이라 부피로 나누면 무게중심이 틀린다.
    # Isaac 에서는 이 합과 무게중심을 MassAPI 에 직접 넣는다.
    group_mass_kg: tuple = (('head', 0.35), ('neck', 0.10), ('wand', 0.35), ('handle', 0.15), ('top', 0.10))

    @property
    def mass_kg(self) -> float:
        return sum(m for _, m in self.group_mass_kg)

    @property
    def wand_top_m(self) -> float:
        """막대 끝 높이 (마개 아래)."""
        return self.grip_center_m - self.grip_block_m[2] / 2 - self.grip_neck_m[2] - self.top_cap_m[1]

    @property
    def length_m(self) -> float:
        return self.grip_center_m + self.grip_block_m[2] / 2

    @property
    def grasp_m(self) -> float:
        """그리퍼가 쥐는 곳(손잡이 블록 가운데) 높이 (헤드 밑면에서)."""
        return self.grip_center_m

    @property
    def center_of_mass_m(self) -> float:
        """무게중심 높이 (부품 무리별 질량으로 계산, 헤드 밑면에서)."""
        return tool_center_of_mass_z(self.parts(), dict(self.group_mass_kg))

    def parts(self) -> list:
        """
        흡입기 부품 [(이름, 모양, 크기, 중심, 회전 xyz deg 또는 None, 충돌 여부, 색 이름)] (도구 프레임).

        이름으로 질량 무리를 정한다 (TOOL_PART_GROUPS).
        """
        hx, hy, hz = self.head_size_m
        nr, n0, n1 = self.neck_m
        wr, w1 = self.wand_radius_m, self.wand_top_m
        cap_r, cap_h = self.top_cap_m
        bx, by, bz = self.grip_block_m
        gx, gy, gz = self.grip_neck_m
        root, end, direction = hose_port_in_tool(self)
        cuff_rot = (0.0, 90.0, 0.0) if abs(direction[0]) > 0.5 else (90.0, 0.0, 0.0)
        return [
            # 바닥 헤드: 본체는 립보다 3 mm 위, 립(고무)이 바닥 쪽으로 튀어나온 모양
            ('Head', 'cube', (hx, hy * 0.8, hz - 0.003), (0, 0, 0.003 + (hz - 0.003) / 2), None, True, 'body'),
            ('LipFront', 'cube', (hx, 0.008, 0.012), (0, hy / 2 - 0.004, 0.006), None, True, 'dark'),
            ('LipBack', 'cube', (hx, 0.008, 0.012), (0, -hy / 2 + 0.004, 0.006), None, True, 'dark'),
            ('CapL', 'cube', (0.012, hy, hz), (-hx / 2, 0, hz / 2), None, True, 'dark'),
            ('CapR', 'cube', (0.012, hy, hz), (hx / 2, 0, hz / 2), None, True, 'dark'),
            ('SuctionSlit', 'cube', (hx * 0.85, 0.012, 0.002), (0, 0, 0.0035), None, False, 'dark'),
            ('HeadTop', 'cube', (hx * 0.5, hy * 0.6, 0.012), (0, 0, hz + 0.006), None, True, 'dark'),
            ('Swivel', 'sphere', (nr * 1.2,), (0, 0, n0 + 0.01), None, True, 'dark'),
            ('Neck', 'cylinder', (nr, n1 - n0), (0, 0, (n0 + n1) / 2), None, True, 'dark'),
            ('Wand', 'cylinder', (wr, w1 - n1), (0, 0, (n1 + w1) / 2), None, True, 'metal'),
            ('TopCap', 'cylinder', (cap_r, cap_h), (0, 0, w1 + cap_h / 2), None, True, 'dark'),
            ('GripNeck', 'cube', (gx, gy, gz), (0, 0, w1 + cap_h + gz / 2), None, True, 'dark'),
            ('GripBlock', 'cube', (bx, by, bz), (0, 0, self.grip_center_m), None, True, 'grip'),
            ('HoseCuff', 'cylinder', self.hose_cuff_m, tuple((root + end) / 2), cuff_rot, False, 'body'),
        ]


@dataclass
class GripperGeometry:
    """
    데모가 link_6 에 다는 평행 2지 그리퍼 (OnRobot RG2 규격: 최대 힘 40 N, 최대 벌림 110 mm). 프레임 = link_6 플랜지.

    z = 플랜지에서 손가락 쪽, x = 조 방향. 손바닥(palm) 아래로 손가락 두 개가 x 로 미끄러진다 (prismatic 관절).
    손가락 안쪽 끝에 턱(lip)이 있어 손잡이 블록 밑면을 받친다. 크기를 정확히 아는 그리퍼라 TCP 도 계산으로 정확하다.
    """

    palm_size_m: tuple = (0.09, 0.06, 0.05)          # 손바닥 x(조 방향), y, z(플랜지에서 아래로)
    finger_m: tuple = (0.012, 0.030, 0.075)          # 손가락 두께(x), 폭(y), 길이(손바닥 밑에서 끝까지)
    lip_m: tuple = (0.007, 0.006)                    # 손가락 끝 안쪽 턱 길이(x), 높이
    lip_gap_m: float = 0.002                         # 쥘 때 블록 밑면과 턱 윗면 사이 (내려갈 때 블록에 안 닿게)
    stroke_m: float = 0.110                          # 최대 벌림 (안쪽 면 사이)
    open_m: float = 0.070                            # 다가갈 때 벌림 (블록 30 mm + 턱 2 × 7 mm + 여유)
    grip_force_n: float = 40.0                       # 손가락 하나가 누르는 최대 힘 (드라이브 maxForce)
    close_sec: float = 1.0                           # 벌림에서 닫힘까지 목표를 옮기는 시간
    finger_mass_kg: float = 0.08
    palm_mass_kg: float = 0.5                        # 손바닥 + 구동부 (RG2 전체 0.65 kg 남짓)

    def tcp_offset_m(self, tool: ToolGeometry) -> float:
        """플랜지 → TCP(쥘 때 손잡이 블록 가운데) 거리. 블록 밑면이 턱 윗면보다 lip_gap_m 위에 오는 높이."""
        return self.palm_size_m[2] + self.finger_m[2] - self.lip_m[1] - self.lip_gap_m - tool.grip_block_m[2] / 2


def _part_volume(shape: str, size: tuple) -> float:
    if shape == 'cube':
        return float(np.prod(size))
    if shape == 'cylinder':
        return math.pi * size[0] ** 2 * size[1]
    if shape == 'sphere':
        return 4.0 / 3.0 * math.pi * size[0] ** 3
    raise ValueError(f'모양을 모릅니다: {shape}')


TOOL_PART_GROUPS = {
    'Head': 'head', 'LipFront': 'head', 'LipBack': 'head', 'CapL': 'head', 'CapR': 'head', 'HeadTop': 'head',
    'SuctionSlit': 'head', 'Swivel': 'neck', 'Neck': 'neck', 'Wand': 'wand', 'TopCap': 'top', 'HoseCuff': 'top',
    'GripNeck': 'handle', 'GripBlock': 'handle',
}


def tool_center_of_mass_z(parts: list, group_mass_kg: dict) -> float:
    """
    무게중심 높이 (도구 프레임 m). 무리마다 질량을 주고, 무리 안에서는 부피 가중 중심에 그 질량이 있다고 본다.

    parts: ToolGeometry.parts() 형식, group_mass_kg: {무리 이름: kg}.
    """
    groups = {}
    for name, shape, size, center, _, _, _ in parts:
        vol, moment = groups.get(TOOL_PART_GROUPS[name], (0.0, 0.0))
        volume = _part_volume(shape, size)
        groups[TOOL_PART_GROUPS[name]] = (vol + volume, moment + volume * center[2])
    total = sum(group_mass_kg[g] for g in groups)
    return sum(group_mass_kg[g] * moment / vol for g, (vol, moment) in groups.items()) / total


@dataclass
class HolsterGeometry:
    """
    몸체 위 흡입기 거치대: 헤드가 들어가는 받침 쟁반 + 막대를 걸어 두는 U자 걸이 기둥 (base_link 프레임 m).

    흡입기는 헤드를 아래로 세워 둔다 (헤드 폭 = approach_deg 방향). 그리퍼가 위에서 내려와 손잡이 블록을 쥐고,
    lift_m 만큼 들어 쟁반 벽을 넘긴 뒤 걸이가 열린 쪽(approach_deg 반대)으로 빼낸다. 기둥은 approach_deg 쪽 끝.
    위치·방향은 후보 8곳(x 0.25/0.10/-0.05, y ±0.28 × 0°/180°)마다 전체 경로를 계산해 골랐다:
    7곳이 되고(팔 링크·몸체 간격 2.9 cm, 기울기 0.02°) 그중 경로가 가장 짧은 몸체 앞 오른쪽.
    걸이가 앞(+x)으로 열려 빼는 방향이 청소하러 가는 방향과 같고, 기존 2칸 홀더(뒤 가운데)와 멀다.
    """

    center_xy_m: tuple = (0.25, -0.28)
    approach_deg: Optional[float] = 180.0            # 헤드 폭·기둥 방향 (None = 팔 축 → 거치대 방향)
    tray_floor_m: float = 0.008                      # 쟁반 바닥 두께 (헤드가 놓이는 높이)
    tray_wall_m: tuple = (0.006, 0.03)               # 쟁반 벽 두께, 높이
    tray_margin_m: float = 0.012                     # 헤드와 쟁반 벽 사이 여유
    fork_height_m: float = 0.30                      # U자 걸이 높이 (쟁반 바닥에서, 손가락 끝보다 10 cm 아래)
    fork_gap_m: float = 0.006                        # 막대와 걸이 사이 여유
    fork_bar_m: tuple = (0.012, 0.02)                # 걸이 팔 굵기, 두께(높이)
    post_size_m: tuple = (0.03, 0.03)                # 기둥 단면 (다가가는 방향, 조 방향)


@dataclass
class CleanParams:
    """청소 데모 설정. 좌표는 base_link 프레임 m (main_robot.usd 값 기준)."""

    tool: ToolGeometry = field(default_factory=ToolGeometry)
    holster: HolsterGeometry = field(default_factory=HolsterGeometry)
    gripper: GripperGeometry = field(default_factory=GripperGeometry)
    floor_z_m: float = -0.10                         # base_link 기준 바닥 높이 (/ridgeback 이 0.1 m 위)
    nozzle_gap_m: float = 0.01                       # 청소 중 헤드 밑면과 바닥 사이
    deck_top_m: float = 0.716                        # 로봇 몸체 윗면
    deck_half_m: tuple = (0.466, 0.395)              # 몸체 반폭 x, y
    lift_m: float = 0.04                             # 거치대 쟁반 벽(0.03)을 넘기는 높이
    approach_back_m: float = 0.05                    # 잡기 전에 손잡이 블록 위에서 기다리는 높이 (위에서 내려간다)
    retreat_m: float = 0.16                          # 든 뒤 U자 걸이에서 빼내는 거리 (걸이가 열린 쪽으로)
    front_clearance_m: float = 0.04                  # 몸체 앞 모서리와 헤드 뒤끝 사이 (원호 끝에서)
    carry_clearance_m: float = 0.03                  # 몸체 위로 옮길 때 헤드 밑면과 몸체 윗면 사이 (lift 에 더함)
    # 청소 범위 (헤드 가운데가 지나가는 범위). 앞에서 다가가는 자세로 팔이 바닥까지 닿고 팔 링크(굵기 포함)가
    # 몸체 위로 지나가는 곳 (손잡이 0.56 m 기준 계산: x 0.80~1.08, y ±0.28 에서 몸체와 4 cm 이상) 안쪽으로 골랐다.
    # 헤드 폭(0.24)이 앞뒤라 실제로 닦이는 곳은 x 0.72~1.08, y ±0.235.
    # AMR 은 유출 지점이 이 범위 가운데(x 0.90, y 0)에 오도록 멈춘다.
    area_x_m: tuple = (0.84, 0.96)
    area_y_m: tuple = (-0.20, 0.20)
    grid_waypoints: tuple | None = None              # base_link XY (m), optional
    sweep_step_m: float = 0.12                       # 줄 간격 (헤드 폭 0.24 의 절반 → 겹쳐 지나감)
    hover_m: float = 0.10                            # 청소 시작 전 바닥 위 높이
    clean_heading_deg: float = 0.0                   # 청소 중 헤드 폭 방향 (0 = 앞뒤 x, 손목을 돌려 맞춘다)
    cart_speed_mps: float = 0.10                     # 직선 구간 평균 속도 (가운데 최고 속도는 1.5 배)
    # 직선 구간 최대 가속도. 손잡이에서 무게중심까지 약 0.2 m: 1.2 kg × 0.3 × 0.2 ≈ 0.07 N·m (흔들림 작게)
    max_cart_accel_mps2: float = 0.3
    stop_turn_deg: float = 30.0                      # 경유점에서 방향이 이보다 크게 꺾이면 멈췄다 간다
    joint_speed_rad_s: float = 0.6
    grip_dwell_sec: float = 1.5                      # 쥐기·놓기 기다림 (그리퍼 close_sec 보다 길게)
    # 몸체 안 흡입 펌프·탱크로 들어가는 흡입구 (몸체 윗면에 튀어나온 짧은 관). 빨아들인 액체는 몸체 안에 모인다.
    # 위치와 연결구 방향(tool.hose_cuff_axis)은 후보 24 조합(흡입구 6곳 × '+x' '-x' '+y' '-y')을 경로 전체로 그려 보고,
    # 호스가 팔·그리퍼·흡입기·거치대와 늘 떨어지고 팔이 흡입구 관에서도 멀리(17 cm 이상) 지나가는 것을 골랐다
    inlet_xy_m: tuple = (0.30, 0.30)
    inlet_m: tuple = (0.024, 0.05)                   # 흡입구 관 반지름, 높이
    hose_radius_m: float = 0.016                     # 호스 바깥 반지름
    hose_length_m: float = 1.6                       # 몸체 안 릴에 감긴 호스 전체 길이 (경로 중 최대 1.21 m 풀림)
    # 릴: 두 끝 거리 × 비율 + 여유 만큼만 풀려 나오고 나머지는 감겨 있다 (늘어져 흔들리지 않게)
    hose_slack_ratio: float = 1.12
    hose_slack_extra_m: float = 0.08
    arm_link_radius_m: float = 0.075                 # 호스가 피해 갈 팔 링크 반지름 (M0609 링크 + 여유)
    arm_body_radius_m: float = 0.06                  # 몸체·거치대와 간격을 잴 때 팔 링크 굵기 (반지름)
    gripper_radius_m: float = 0.06                   # 호스가 피해 갈 그리퍼 반지름 (손바닥 반 대각선 + 여유)

    @property
    def grasp_from_bottom_m(self) -> float:
        return self.tool.grasp_m

    @property
    def tcp_offset_m(self) -> float:
        """link_6 플랜지 → TCP (그리퍼가 쥔 손잡이 블록 가운데)."""
        return self.gripper.tcp_offset_m(self.tool)


@dataclass
class Segment:
    """경로 한 구간: 관절 경유점과 각 경유점까지 걸리는 시간."""

    name: str
    q: np.ndarray                  # (N, 6) rad
    dt: np.ndarray                 # (N,) s, 앞 점에서 이 점까지
    gripper_closed: bool
    tool_attached: bool
    cleaning: bool = False
    stops: tuple = ()              # 처음·끝 말고 멈췄다 가는 경유점 번호 (방향이 크게 꺾이는 곳)


@dataclass
class Plan:
    """전체 경로. sample(t) 로 시각별 명령을 꺼낸다."""

    segments: list
    tool_in_tcp: np.ndarray        # TCP → 도구 원점(헤드 밑면) 변환
    tool_rest: np.ndarray          # 거치대에 세워 둔 도구 자세 (base_link 기준)
    worst_ik_error_m: float = 0.0
    starts: list = field(default_factory=list)

    def __post_init__(self):
        """구간마다 시작 시각을 미리 계산한다."""
        t, self.starts = 0.0, []
        for seg in self.segments:
            self.starts.append(t)
            t += float(seg.dt.sum())
        self.duration_sec = t

    def sample(self, t: float) -> tuple:
        """
        시각 t 의 (q rad, 구간).

        구간 처음·끝과 stops 에서만 부드럽게 멈췄다 출발하고(smoothstep), 그 사이 경유점은 멈추지 않고 지나간다.
        (경유점마다 멈추면 2 cm 마다 출발·정지를 되풀이해 순간 가속도가 3 m/s² 가까이 되고, 든 흡입기가 흔들린다)
        """
        t = min(max(t, 0.0), self.duration_sec)
        for start, seg in zip(self.starts, self.segments):
            end = start + float(seg.dt.sum())
            if t <= end or seg is self.segments[-1]:
                cum = np.cumsum(seg.dt)
                local = t - start
                ends = [0, *sorted(seg.stops), len(seg.q) - 1]
                for a, b in zip(ends[:-1], ends[1:]):
                    if local <= cum[b] or b == ends[-1]:
                        span = cum[b] - cum[a]
                        u = min(max((local - cum[a]) / span, 0.0), 1.0) if span > 0 else 1.0
                        local = cum[a] + u * u * (3 - 2 * u) * span      # 부드럽게 출발·정지
                        break
                return _interpolate(seg.q, cum, local), seg
        return self.segments[-1].q[-1], self.segments[-1]


def _interpolate(qs: np.ndarray, cum: np.ndarray, local: float) -> np.ndarray:
    """누적 시각 cum 에 놓인 경유점 qs 사이를 시각 local 에서 선형 보간."""
    i = int(np.searchsorted(cum, local))
    if i <= 0:
        return qs[0].copy()
    if i >= len(qs):
        return qs[-1].copy()
    span = cum[i] - cum[i - 1]
    k = (local - cum[i - 1]) / span if span > 0 else 1.0
    return qs[i - 1] + k * (qs[i] - qs[i - 1])


def tcp_rotation(heading_xy) -> np.ndarray:
    """
    위에서 내려와 잡는 TCP 자세. z = 아래 (다가가는 방향), y = heading_xy (흡입기 헤드 폭 방향), x = 조 방향.

    손목(joint_6)을 돌리면 heading 이 바뀐다: 흡입기 헤드 방향을 자유롭게 맞출 수 있다.
    """
    y = np.array([heading_xy[0], heading_xy[1], 0.0])
    y /= np.linalg.norm(y)
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([np.cross(y, z), y, z])


def tool_in_tcp_frame(p: CleanParams) -> np.ndarray:
    """TCP → 도구 원점 변환. 도구 x(헤드 폭) = TCP y, 도구 y = TCP x(조 방향), 도구 z(위) = -TCP z."""
    t = np.eye(4)
    t[:3, :3] = np.column_stack([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    t[:3, 3] = (0.0, 0.0, p.grasp_from_bottom_m)          # 원점(헤드 밑면)은 TCP 에서 아래(TCP +z)로
    return t


def _unit_xy(angle_rad: float) -> np.ndarray:
    return np.array([math.cos(angle_rad), math.sin(angle_rad)])


def _wrap(angle_rad: float) -> float:
    return (angle_rad + math.pi) % (2 * math.pi) - math.pi


class Planner:
    """IK 를 이어 풀면서 구간을 만든다. 경유점은 '도구 원점(헤드 밑면)' 위치로 주고, 흡입기는 늘 세운 자세."""

    def __init__(self, model: ArmModel, params: CleanParams):
        """model: 팔 모델, params: 청소 설정."""
        self.m, self.p = model, params
        self.arm_xy = model.mount[:2, 3]
        self.q = np.zeros(6)
        self.worst = 0.0

    def tcp_target(self, origin_xyz, heading_xy) -> np.ndarray:
        """도구 원점이 origin_xyz 에 오고 헤드 폭이 heading_xy 방향인 TCP 자세 (위에서 잡고 흡입기 세움)."""
        t = np.eye(4)
        t[:3, :3] = tcp_rotation(heading_xy)
        t[:3, 3] = np.asarray(origin_xyz, float) + np.array([0.0, 0.0, self.p.grasp_from_bottom_m])
        return t

    def origin_now(self) -> np.ndarray:
        """지금 관절값에서 도구 원점."""
        return self.m.fk(self.q)[:3, 3] - np.array([0.0, 0.0, self.p.grasp_from_bottom_m])

    def heading_now(self) -> float:
        """지금 흡입기 헤드 폭 방향 = TCP y 의 수평 방향 (rad)."""
        y = self.m.fk(self.q)[:3, 1]
        return math.atan2(y[1], y[0])

    def solve(self, target: np.ndarray, seed=None, where: str = '') -> np.ndarray:
        """IK. 이어 풀기가 국소해에 걸리면 주변 여러 시작값으로 다시 풀고 지금 자세와 가장 가까운 해를 고른다."""
        start = self.q if seed is None else np.asarray(seed, float)
        q, pos_err, rot_err = self.m.ik(target, start)
        if pos_err > 2e-3 or rot_err > 0.02:
            rng = np.random.default_rng(0)
            best = None
            for _ in range(40):
                cand, pe, re = self.m.ik(target, start + rng.normal(0, 0.6, 6), iterations=200)
                if pe < 2e-3 and re < 0.02:
                    dist = np.abs(cand - start).max()
                    if best is None or dist < best[0]:
                        best = (dist, cand, pe, re)
            if best is not None:
                _, q, pos_err, rot_err = best
        if pos_err > 0.01 or rot_err > 0.05:
            raise RuntimeError(f'IK 실패 ({where}): 목표 {np.round(target[:3, 3], 3)}, '
                               f'위치 오차 {pos_err * 1000:.0f} mm, 자세 오차 {math.degrees(rot_err):.1f}°')
        self.worst = max(self.worst, pos_err)
        self.q = q
        return q

    def joint_move(self, name, q_goal, closed, attached) -> Segment:
        """관절 공간 직선 보간. 중간에 흡입기가 기울 수 있어 흡입기를 들지 않았을 때만 쓴다."""
        if attached:
            raise ValueError(f'흡입기를 든 채 관절 보간은 쓰지 않습니다 ({name}): path() 를 쓰세요')
        q_goal = np.asarray(q_goal, float)
        dq = np.abs(q_goal - self.q).max()
        n = max(int(dq / 0.05), 1)
        qs = np.array([self.q + (q_goal - self.q) * k / n for k in range(n + 1)])
        total = max(dq / self.p.joint_speed_rad_s, 0.5)
        seg = Segment(name, qs, np.concatenate([[0.0], np.full(n, total / n)]), closed, attached)
        self.q = q_goal.copy()
        return seg

    def path(self, name, points, closed, attached, cleaning=False, heading_rad=None) -> Segment:
        """
        도구 원점 경유점들을 직선으로 잇는다 (2 cm 간격으로 IK). 흡입기는 늘 세운 자세.

        heading_rad: 끝에서 헤드 폭이 향할 방향. 주면 지금 방향에서 그 방향까지 지나온 거리에 비례해 손목을 돌린다.
        """
        qs, dts = [self.q.copy()], [0.0]
        prev = self.origin_now()
        a0 = self.heading_now()
        a1 = a0 if heading_rad is None else a0 + _wrap(heading_rad - a0)
        points = [np.asarray(pt, float) for pt in points]
        starts = [prev] + points[:-1]
        legs = [float(np.linalg.norm(b - a)) for a, b in zip(starts, points)]
        total, done = max(sum(legs), 1e-9), 0.0
        leg_ends = []
        for point, leg in zip(points, legs):
            steps = max(int(leg / 0.02), 1)
            for k in range(1, steps + 1):
                frac = (done + leg * k / steps) / total
                target = self.tcp_target(prev + (point - prev) * k / steps, _unit_xy(a0 + (a1 - a0) * frac))
                qs.append(self.solve(target, where=name))
                dts.append(leg / steps / self.p.cart_speed_mps)
            leg_ends.append(len(qs) - 1)
            done += leg
            prev = point
        stops = _turn_stops(starts, points, leg_ends, self.p.stop_turn_deg)
        dts = _limit_accel(np.array(dts), [0, *stops, len(qs) - 1], np.array([*starts[:1], *points]),
                           [0, *leg_ends], self.p.max_cart_accel_mps2)
        return Segment(name, np.array(qs), dts, closed, attached, cleaning, tuple(stops))

    def dwell(self, name, closed, attached) -> Segment:
        """제자리에서 기다림 (그리퍼 여닫기)."""
        return Segment(name, np.array([self.q, self.q]), np.array([0.0, self.p.grip_dwell_sec]), closed, attached)


def _turn_stops(starts, points, leg_ends, turn_deg: float) -> list:
    """다음 직선과 방향이 turn_deg 넘게 꺾이는 경유점 번호 (마지막 경유점은 어차피 멈추므로 뺀다)."""
    stops = []
    for i in range(len(points) - 1):
        d0, d1 = points[i] - starts[i], points[i + 1] - starts[i + 1]
        n0, n1 = np.linalg.norm(d0), np.linalg.norm(d1)
        if n0 < 1e-9 or n1 < 1e-9:
            continue
        if math.degrees(math.acos(np.clip(d0 @ d1 / (n0 * n1), -1.0, 1.0))) > turn_deg:
            stops.append(leg_ends[i])
    return stops


def _limit_accel(dts: np.ndarray, ends: list, corners: np.ndarray, corner_index: list, max_accel: float) -> np.ndarray:
    """
    멈춤 사이 한 토막을 smoothstep 으로 달릴 때 최고 가속도(6 × 거리 / 시간²)가 max_accel 을 넘지 않게 시간을 늘린다.

    ends: 멈추는 경유점 번호들, corners·corner_index: 직선 꺾이는 점(도구 원점)과 그 경유점 번호 (토막 길이 계산용).
    """
    dts = dts.copy()
    lookup = dict(zip(corner_index, corners))
    for a, b in zip(ends[:-1], ends[1:]):
        inside = [lookup[i] for i in corner_index if a <= i <= b]
        length = sum(float(np.linalg.norm(y - x)) for x, y in zip(inside[:-1], inside[1:]))
        span = float(dts[a + 1:b + 1].sum())
        need = math.sqrt(6.0 * length / max_accel) if max_accel > 0 else 0.0
        if span > 0 and need > span:
            dts[a + 1:b + 1] *= need / span
    return dts


def sweep_points(p: CleanParams, z: float) -> list:
    """청소 범위를 덮는 경유점: 옆(y)으로 훑고 앞뒤(x)로 줄을 옮긴다 (헤드 폭이 x 방향)."""
    x0, x1 = p.area_x_m
    lanes = list(np.arange(x0, x1 + 1e-6, p.sweep_step_m))
    if lanes[-1] < x1 - 1e-6:
        lanes.append(x1)
    points = []
    for i, x in enumerate(lanes):
        ys = p.area_y_m if i % 2 == 0 else p.area_y_m[::-1]
        points += [(x, ys[0], z), (x, ys[1], z)]
    return points


def holster_approach(p: CleanParams) -> np.ndarray:
    """
    거치대 방향 수평 단위벡터 (approach_deg, 없으면 팔 축 → 거치대).

    U자 걸이 기둥이 이쪽 끝에 있고 걸이는 반대쪽으로 열려 있다. 흡입기 헤드 폭도 이 방향으로 둔다.
    """
    if p.holster.approach_deg is not None:
        return _unit_xy(math.radians(p.holster.approach_deg))
    radial = np.asarray(p.holster.center_xy_m, float) - default_mount()[:2, 3]
    return radial / np.linalg.norm(radial)


def rest_pose(p: CleanParams) -> np.ndarray:
    """거치대에 세워 둔 흡입기 자세 (base_link): 헤드 밑면이 쟁반 바닥 위, 헤드 폭 = holster_approach."""
    t = np.eye(4)
    t[:3, :3] = tcp_rotation(holster_approach(p)) @ tool_in_tcp_frame(p)[:3, :3]
    t[:3, 3] = (*p.holster.center_xy_m, p.deck_top_m + p.holster.tray_floor_m)
    return t


def holster_parts(p: CleanParams) -> list:
    """
    거치대 부품 [(이름, 크기 (x, y, z), 4x4 자세)] (상자만, base_link 기준). 모두 충돌 있음.

    상자 프레임: x = 다가가는 방향, y = 조 방향, z = 위.
    """
    h, g = p.holster, p.tool
    approach = holster_approach(p)
    rot = np.eye(3)
    rot[:2, 0] = approach
    rot[:2, 1] = (-approach[1], approach[0])
    cx, cy = h.center_xy_m
    base_z = p.deck_top_m
    # 쟁반 안쪽: 헤드 폭(도구 x = 다가가는 방향) × 헤드 앞뒤(조 방향) + 여유
    inner = (g.head_size_m[0] + 2 * h.tray_margin_m, g.head_size_m[1] + 2 * h.tray_margin_m)
    wall_t, wall_h = h.tray_wall_m
    outer = (inner[0] + 2 * wall_t, inner[1] + 2 * wall_t)
    wand_r = g.wand_radius_m
    bar_w, bar_h = h.fork_bar_m
    fork_z = base_z + h.tray_floor_m + h.fork_height_m
    post_d, post_w = h.post_size_m
    post_x = inner[0] / 2 + wall_t + post_d / 2           # 쟁반 너머 (다가가는 방향)
    slot_half = wand_r + h.fork_gap_m                     # U자 안쪽 반폭
    arm_len = post_x - post_d / 2 + slot_half + bar_w     # 기둥에서 팔 쪽으로 막대를 감싸는 길이

    boxes = [
        ('TrayFloor', outer + (h.tray_floor_m,), (0.0, 0.0, base_z + h.tray_floor_m / 2)),
        ('TrayWallNear', (wall_t, outer[1], wall_h), (-outer[0] / 2 + wall_t / 2, 0.0, base_z + wall_h / 2)),
        ('TrayWallFar', (wall_t, outer[1], wall_h), (outer[0] / 2 - wall_t / 2, 0.0, base_z + wall_h / 2)),
        ('TrayWallL', (outer[0], wall_t, wall_h), (0.0, outer[1] / 2 - wall_t / 2, base_z + wall_h / 2)),
        ('TrayWallR', (outer[0], wall_t, wall_h), (0.0, -outer[1] / 2 + wall_t / 2, base_z + wall_h / 2)),
        ('Post', (post_d, post_w, fork_z + bar_h / 2 - base_z), (post_x, 0.0, (base_z + fork_z + bar_h / 2) / 2)),
        ('ForkBack', (bar_w, 2 * (slot_half + bar_w), bar_h), (post_x - post_d / 2 - bar_w / 2, 0.0, fork_z)),
        ('ForkL', (arm_len, bar_w, bar_h), (post_x - post_d / 2 - arm_len / 2, slot_half + bar_w / 2, fork_z)),
        ('ForkR', (arm_len, bar_w, bar_h), (post_x - post_d / 2 - arm_len / 2, -slot_half - bar_w / 2, fork_z)),
    ]
    out = []
    for name, size, local in boxes:
        pose = np.eye(4)
        pose[:3, :3] = rot
        pose[:3, 3] = (cx + rot[0, 0] * local[0] + rot[0, 1] * local[1],
                       cy + rot[1, 0] * local[0] + rot[1, 1] * local[1], local[2])
        out.append((name, size, pose))
    return out


def plan_cleaning(model: ArmModel, p: CleanParams, start_q=None) -> Plan:
    """
    거치대에서 흡입기 꺼내기 → 몸체 위로 돌아 앞 바닥으로 → 지그재그 청소 → 되돌아와 거치대에 넣기 → 처음 자세.

    그리퍼는 손잡이 블록 위 approach_back_m 에서 곧게 내려가 쥐고, 놓은 뒤 곧게 올라온다.
    흡입기를 든 동안은 모든 구간을 데카르트 직선(2 cm 간격 IK)으로 만들어 흡입기가 늘 세워져 있다.
    AMR 은 유출 지점이 청소 범위(area_x_m × area_y_m) 안에 오게 멈춘 뒤 이 경로를 실행한다.
    """
    pl = Planner(model, p)
    pl.q = np.zeros(6) if start_q is None else np.asarray(start_q, float)
    q_start = pl.q.copy()
    rest = rest_pose(p)
    origin_rest = rest[:3, 3]
    approach = holster_approach(p)
    pre = origin_rest + np.array([0.0, 0.0, p.approach_back_m])
    lifted = origin_rest + np.array([0.0, 0.0, p.lift_m])
    pulled = lifted - np.array([*approach * p.retreat_m, 0.0])
    carry = np.array([*pulled[:2], p.deck_top_m + p.lift_m + p.carry_clearance_m])
    clean_z = p.floor_z_m + p.nozzle_gap_m
    a_clean = math.radians(p.clean_heading_deg)
    clean_points = ([(x, y, clean_z) for x, y in p.grid_waypoints]
                    if p.grid_waypoints is not None else sweep_points(p, clean_z))
    start_xy = np.array(clean_points[0][:2])
    hover = np.array([*start_xy, clean_z + p.hover_m])
    # 원호는 헤드 뒤끝이 몸체 앞 모서리를 막 벗어난 곳에서 끝낸다 (몸체 밖 앞쪽 높은 곳은 팔이 안 닿는다).
    # 거기서 바닥 위(hover)로 비스듬히 내려간다. 청소 때 헤드 폭이 앞뒤라 뒤끝 = 가운데 - 헤드 폭/2
    front = np.array([p.deck_half_m[0] + p.tool.head_size_m[0] / 2 + p.front_clearance_m, start_xy[1]])

    segs = []
    target_pre = pl.tcp_target(pre, approach)
    seed = np.array([math.atan2(pre[1] - pl.arm_xy[1], pre[0] - pl.arm_xy[0]), 0.0, 1.5, 0.0, 1.5, 0.0])
    q_pre = pl.solve(target_pre, seed=_best_seed(pl, target_pre, seed), where='잡을 준비')
    pl.q = q_start
    segs.append(pl.joint_move('잡을 준비', q_pre, False, False))
    segs.append(pl.path('손잡이로 다가가기', [origin_rest], False, False))
    segs.append(pl.dwell('잡기', True, False))
    take = [
        pl.path('거치대에서 들기', [lifted], True, True),
        pl.path('걸이에서 빼기', [pulled], True, True),
        pl.path('몸체 위로 올리기', [carry], True, True),
        # 팔 축 둘레 원호로 몸체 위를 돌아 앞으로. 도는 동안 손목을 돌려 헤드 방향을 청소 방향으로 맞춘다
        pl.path('앞으로 옮기기', _arc_points(pl.arm_xy, carry[:2], front, carry[2]), True, True,
                heading_rad=a_clean),
        pl.path('바닥 위로 내리기', [hover], True, True),
        pl.path('바닥으로 내리기', [(*start_xy, clean_z)], True, True),
    ]
    segs += take
    if p.grid_waypoints is not None:
        if len(clean_points) == 1:
            segs.append(Segment('격자 정지 흡입', np.array([pl.q, pl.q]),
                                np.array([0.0, p.grip_dwell_sec]), True, True, True))
        else:
            segs.append(pl.path('격자 청소', clean_points[1:], True, True, cleaning=True))
    else:
        segs.append(pl.path('지그재그 청소', clean_points, True, True, cleaning=True))
    segs.append(pl.path('청소 시작점으로', [(*start_xy, clean_z)], True, True))
    # 돌아올 때는 갈 때 경로를 거꾸로 밟는다 (팔 자세가 중간에 바뀌지 않게)
    back_names = ('바닥에서 들어 올리기', '몸체 높이로 올리기', '뒤로 옮기기', '거치대 높이로 내리기',
                  '걸이에 넣기', '거치대에 내려놓기')
    for seg, name in zip(take[::-1], back_names):
        segs.append(_reversed(seg, name))
    pl.q = take[0].q[0].copy()
    segs.append(pl.dwell('놓기', False, False))
    segs.append(pl.path('손 빼기', [pre], False, False))
    segs.append(pl.joint_move('처음 자세', q_start, False, False))
    return Plan(segs, tool_in_tcp_frame(p), rest, pl.worst)


def _reversed(seg: Segment, name: str) -> Segment:
    """구간을 거꾸로 (같은 경유점, 같은 속도)."""
    last = len(seg.q) - 1
    return Segment(name, seg.q[::-1].copy(), np.concatenate([[0.0], seg.dt[1:][::-1]]),
                   seg.gripper_closed, seg.tool_attached, seg.cleaning, tuple(sorted(last - i for i in seg.stops)))


def _best_seed(pl: Planner, target: np.ndarray, base_seed) -> np.ndarray:
    """여러 시작값으로 풀어 보고 오차가 가장 작은 해를 시작값으로 쓴다."""
    best, best_err = base_seed, 1e9
    for j2 in (-0.6, -0.3, -0.2, 0.0, 0.3):
        for j3 in (1.0, 1.6, 1.8, 2.2, 2.4):
            for j5 in (-1.5, -1.2, 1.2, 1.5):
                seed = np.array(base_seed, float)
                seed[1], seed[2], seed[4] = j2, j3, j5
                q, pe, re = pl.m.ik(target, seed, iterations=150)
                if pe + re * 0.1 < best_err:
                    best, best_err = q, pe + re * 0.1
    return best


def _arc_points(center_xy, from_xy, to_xy, z, step_rad: float = 0.12) -> list:
    """팔 축을 중심으로 from → to 방향으로 도는 원호 (반지름은 두 점 사이를 보간)."""
    center_xy = np.asarray(center_xy, float)
    a0 = math.atan2(from_xy[1] - center_xy[1], from_xy[0] - center_xy[0])
    a1 = math.atan2(to_xy[1] - center_xy[1], to_xy[0] - center_xy[0])
    da = _wrap(a1 - a0)
    r0 = float(np.linalg.norm(np.asarray(from_xy) - center_xy))
    r1 = float(np.linalg.norm(np.asarray(to_xy) - center_xy))
    n = max(int(abs(da) / step_rad), 1)
    return [(center_xy[0] + (r0 + (r1 - r0) * k / n) * math.cos(a0 + da * k / n),
             center_xy[1] + (r0 + (r1 - r0) * k / n) * math.sin(a0 + da * k / n), z) for k in range(1, n + 1)]


def tool_pose(model: ArmModel, plan: Plan, q) -> np.ndarray:
    """관절값 q 에서 잡고 있는 도구의 자세 (base_link 기준)."""
    return model.fk(q) @ plan.tool_in_tcp


def nozzle_position(model: ArmModel, plan: Plan, q) -> np.ndarray:
    """도구 원점(헤드 밑면 가운데) 위치 (base_link 기준)."""
    return tool_pose(model, plan, q)[:3, 3]


def head_covers(tool: np.ndarray, points_xy: np.ndarray, geom: ToolGeometry, margin_m: float = 0.0) -> np.ndarray:
    """바닥 점들이 헤드 밑면(직사각형) 아래에 있는지. tool: 도구 자세 4x4."""
    rel = points_xy - tool[:2, 3]
    ax, ay = tool[:2, 0], tool[:2, 1]
    nx, ny = np.linalg.norm(ax) or 1.0, np.linalg.norm(ay) or 1.0
    u, v = rel @ (ax / nx), rel @ (ay / ny)
    return (np.abs(u) <= geom.head_size_m[0] / 2 + margin_m) & (np.abs(v) <= geom.head_size_m[1] / 2 + margin_m)


def default_m0609_joints() -> list:
    """main_robot.usd(m0609_rg2_physics.usd) 에서 읽은 관절 값. Isaac 에서는 스테이지에서 다시 읽는다."""
    return [
        JointFrame('joint_1', (0, 0, 0.1345), (1, 0, 0, 0), lower_deg=-360, upper_deg=360),
        JointFrame('joint_2', (0, 0.0062, 0), (0.4999, -0.5001, -0.5, -0.5), lower_deg=-360, upper_deg=360),
        JointFrame('joint_3', (0.411, 0, 0), (0.707, 0, 0, 0.7072), lower_deg=-150, upper_deg=150),
        JointFrame('joint_4', (0, -0.368, 0), (0.707, 0.7072, 0, 0), lower_deg=-360, upper_deg=360),
        JointFrame('joint_5', (0, 0, 0), (0.707, -0.7072, 0, 0), lower_deg=-360, upper_deg=360),
        JointFrame('joint_6', (0, -0.121, 0), (0.707, 0.7072, 0, 0), lower_deg=-360, upper_deg=360),
    ]


def default_mount() -> np.ndarray:
    """FixedJoint_Base_M0609: base_link → 팔 base_link."""
    return make_pose((0.3, 0.0, 0.7158))


def tool_sample_points(tool: np.ndarray, geom: ToolGeometry) -> list:
    """충돌 확인용 도구 표면 점들 (축 위 + 헤드 네 모서리 + 호스 연결구 끝)."""
    pts = [tool[:3, 3] + tool[:3, 2] * s for s in np.linspace(0, geom.length_m, 10)]
    hx, hy, hz = geom.head_size_m
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (0.0, hz):
                pts.append((tool @ np.array([sx * hx / 2, sy * hy / 2, sz, 1.0]))[:3])
    pts.append((tool @ np.append(hose_port_in_tool(geom)[1], 1.0))[:3])
    return pts


def arm_centerline_points(model: ArmModel, q, per_link: int = 8) -> list:
    """link_1 원점 ~ TCP 사이 관절 원점을 잇는 선분 위 점들 (base_link). 팔 바닥(link_1 아래)은 몸체에 고정이라 뺀다."""
    frames = model.link_frames(q)
    points = []
    for a, b in zip(frames[1:-1], frames[2:]):
        for k in np.linspace(0.0, 1.0, per_link, endpoint=False):
            points.append(a[:3, 3] + (b[:3, 3] - a[:3, 3]) * k)
    points.append(frames[-1][:3, 3])
    return points


def held_tool_pose(model: ArmModel, plan: Plan, q, attached: bool) -> np.ndarray:
    """지금 도구 자세 (base_link): 잡고 있으면 손을 따라가고, 아니면 거치대 보관 자세."""
    return tool_pose(model, plan, q) if attached else plan.tool_rest


def _in_box(point, size, pose, margin_m: float) -> float:
    """점이 상자 안으로 들어간 깊이 (밖이면 음수: 표면까지 거리의 반대)."""
    local = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    return float(np.min(np.asarray(size) / 2 + margin_m - np.abs(local)))


def clearance_report(model: ArmModel, plan: Plan, p: CleanParams, samples: int = 800) -> dict:
    """
    경로를 따라 팔·도구가 로봇 몸체(상자) 안이나 바닥 밑으로 들어가는지, 거치대에 부딪히는지, 흡입기가 기우는지 본다.

    팔은 관절 원점만이 아니라 원점 사이 선분(링크 중심선)을 촘촘히 보고 링크 굵기(arm_body_radius_m)를 뺀다
    (원점만 보면 다 펴진 팔이 몸체 모서리를 가로지르는 것을 놓친다).
    반환: deck/floor 간격 (m, 음수면 파고듦), holster_penetration_m (팔·든 도구가 거치대 상자 안으로 들어간
    최대 깊이, 0 이하여야 함), max_tilt_deg (흡입기 막대가 수직에서 기운 최대 각도).
    """
    worst_deck, worst_floor, where_deck, where_floor = 1e9, 1e9, '', ''
    worst_holster, where_holster, worst_tilt = -1e9, '', 0.0
    hx, hy = p.deck_half_m
    boxes = holster_parts(p)
    for t in np.linspace(0, plan.duration_sec, samples):
        q, seg = plan.sample(t)
        arm_pts = arm_centerline_points(model, q)
        attached = seg.tool_attached
        tool = held_tool_pose(model, plan, q, attached)
        tool_pts = tool_sample_points(tool, p.tool)
        radius = p.arm_body_radius_m
        for pt, r in [(pt, radius) for pt in arm_pts] + [(pt, 0.0) for pt in (tool_pts if attached else [])]:
            if abs(pt[0]) < hx + r and abs(pt[1]) < hy + r:
                gap = pt[2] - r - p.deck_top_m
                if gap < worst_deck:
                    worst_deck, where_deck = gap, seg.name
            if pt[2] - r - p.floor_z_m < worst_floor:
                worst_floor, where_floor = pt[2] - r - p.floor_z_m, seg.name
        # 거치대: 팔 링크는 굵기만큼, 들고 있는 도구는 쟁반 바닥·벽 접촉 직전까지 (여유 0)
        for pt, margin in [(pt, radius) for pt in arm_pts] + [(pt, -0.002) for pt in (tool_pts if attached else [])]:
            for name, size, pose in boxes:
                depth = _in_box(pt, size, pose, margin)
                if depth > worst_holster:
                    worst_holster, where_holster = depth, f'{seg.name} ({name})'
        if attached:
            worst_tilt = max(worst_tilt, math.degrees(math.acos(min(1.0, abs(float(tool[2, 2]))))))
    return {'deck_clearance_m': worst_deck, 'deck_where': where_deck,
            'floor_clearance_m': worst_floor, 'floor_where': where_floor,
            'holster_penetration_m': worst_holster, 'holster_where': where_holster,
            'max_tilt_deg': worst_tilt}


# ── 호스 (보이기만 하는 모양, 물리 없음) ─────────────────────
def hose_port_in_tool(geom: ToolGeometry) -> tuple:
    """
    도구 프레임에서 호스 연결구. 반환: (뿌리 점, 끝 점, 바깥 방향 단위벡터).

    연결구는 막대 옆(hose_port_height_m)에서 hose_cuff_axis 방향(수평)으로 나온 관. 호스는 끝 점에서 바깥으로 나간다.
    """
    direction = axis_vector(geom.hose_cuff_axis)
    if abs(direction[2]) > 0.5:
        raise ValueError(f'hose_cuff_axis 는 수평이어야 합니다 (막대 옆 연결구): {geom.hose_cuff_axis}')
    root = np.array([0.0, 0.0, geom.hose_port_height_m]) + direction * geom.wand_radius_m
    return root, root + direction * geom.hose_cuff_m[1], direction


def deck_inlet(p: CleanParams) -> tuple:
    """몸체 윗면 흡입구 관 끝 (base_link) 과 호스가 나가는 방향 (위)."""
    return np.array([*p.inlet_xy_m, p.deck_top_m + p.inlet_m[1]]), np.array([0.0, 0.0, 1.0])


HOSE_DRAPE_SLOPE = 2.5   # 몸체 모서리에서 흘러내리는 기울기 (밖으로 1 m 당 내려가는 높이)
HOSE_EDGE_ROUND_M = 0.05  # 모서리 바깥 이만큼은 몸체 높이로 받친다 (호스 마디가 모서리를 가로질러 뚫지 않게)
HOSE_PUSH_PASSES = 4      # 받침·장애물 밀어내기를 번갈아 하는 횟수 (장애물 사이에 낀 점이 자리 잡게)
HOSE_PUSH_MARGIN_M = 0.006  # 점을 표면보다 이만큼 더 밀어낸다 (점 사이 직선 마디가 둥근 표면을 깎아 들어가는 만큼)


def hose_paid_out_m(start, end, p: CleanParams) -> float:
    """릴에서 풀려 나온 호스 길이: 두 끝 거리에 여유를 더하되 호스 전체 길이를 넘지 않는다."""
    chord = float(np.linalg.norm(np.asarray(end, float) - np.asarray(start, float)))
    return min(p.hose_length_m, chord * p.hose_slack_ratio + p.hose_slack_extra_m)


def hose_obstacles(model: ArmModel, q, tool: np.ndarray, p: CleanParams) -> list:
    """
    호스가 뚫고 지나가면 안 되는 캡슐 [(끝 a, 끝 b, 반지름)] (base_link). 반지름에 호스 반지름을 더해 둔다.

    팔 링크(관절 원점 사이 선분), 그리퍼(link_6 → TCP), 흡입기 막대·헤드, 거치대 기둥.
    """
    r = p.hose_radius_m
    frames = model.link_frames(q)
    caps = []
    for a, b in zip(frames[:-2], frames[1:-1]):
        caps.append((a[:3, 3], b[:3, 3], p.arm_link_radius_m + r))
    caps.append((frames[-2][:3, 3], frames[-1][:3, 3], p.gripper_radius_m + r))
    g = p.tool
    caps.append(((tool @ np.array([0, 0, g.neck_m[1], 1.0]))[:3], (tool @ np.array([0, 0, g.length_m, 1.0]))[:3],
                 g.top_cap_m[0] + r))
    hx = g.head_size_m[0] / 2
    caps.append(((tool @ np.array([-hx, 0, g.head_size_m[2] / 2, 1.0]))[:3],
                 (tool @ np.array([hx, 0, g.head_size_m[2] / 2, 1.0]))[:3], g.head_size_m[1] / 2 + r))
    for name, size, pose in holster_parts(p):
        if name == 'Post':
            half = np.array([0.0, 0.0, size[2] / 2])
            caps.append((pose[:3, 3] - half, pose[:3, 3] + half, max(size[0], size[1]) / 2 * 1.42 + r))
    return caps


def _segment_closest(points: np.ndarray, a, b) -> np.ndarray:
    """점들에서 선분 a-b 위 가장 가까운 점."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    denom = float(ab @ ab)
    if denom < 1e-12:
        return np.broadcast_to(a, points.shape).copy()
    s = np.clip((points - a) @ ab / denom, 0.0, 1.0)
    return a + s[:, None] * ab


def _perpendicular_up(axis: np.ndarray) -> np.ndarray:
    """축에 수직인 방향 중 가장 위쪽 (축이 세로면 +x)."""
    length = float(np.linalg.norm(axis))
    unit = axis / length if length > 1e-9 else np.zeros(3)
    for helper in (np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])):
        perp = helper - (helper @ unit) * unit
        if np.linalg.norm(perp) > 0.1:
            return perp / np.linalg.norm(perp)
    return np.array([0.0, 1.0, 0.0])


def _push_out_of_capsules(points: np.ndarray, obstacles) -> np.ndarray:
    """
    캡슐 안에 들어간 점을 가장 가까운 표면으로 밀어낸다 (points 를 바꾸고 돌려준다).

    축 위에 딱 있는 점은 축에 수직인 위쪽으로 민다. 한계: 호스 곡선이 캡슐 축을 정확히 가로지르면 이웃한 두 점이
    양쪽으로 갈라져 그 사이 마디가 캡슐을 지날 수 있다 (실제 경로는 hose_report 로 확인하고, 데모가 시작할 때 출력).
    캡슐마다 감쌀 쪽을 정하는 방식도 해 봤지만 프레임마다 쪽이 뒤집혀 호스가 크게 튀어서 쓰지 않는다.
    """
    for a, b, radius in obstacles:
        closest = _segment_closest(points, a, b)
        offset = points - closest
        dist = np.linalg.norm(offset, axis=1)
        target = radius + HOSE_PUSH_MARGIN_M
        inside = dist < target
        if not inside.any():
            continue
        direction = np.where(dist[:, None] > 1e-9, offset / np.maximum(dist, 1e-9)[:, None],
                             _perpendicular_up(np.asarray(b, float) - np.asarray(a, float)))
        points[inside] = closest[inside] + direction[inside] * target
    return points


def _bezier(p0, p1, p2, p3, u: np.ndarray) -> np.ndarray:
    u = u[:, None]
    return (1 - u) ** 3 * p0 + 3 * (1 - u) ** 2 * u * p1 + 3 * (1 - u) * u ** 2 * p2 + u ** 3 * p3


def _polyline_length(points: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def hose_points(start, start_dir, end, end_dir, length_m: float, segments: int, p: CleanParams,
                obstacles=()) -> tuple:
    """
    길이가 정해진 호스 모양 (양 끝 방향을 따라 나온 뒤 중력으로 처진 3차 베지어 곡선).

    몸체 윗면·바닥 아래로 들어간 점은 그 위로 올리고, 팔·그리퍼·흡입기·거치대 캡슐(obstacles) 안의 점은
    표면으로 밀어낸다 (_keep_hose_outside). 이렇게 맞춘 뒤의 곡선 길이가 length_m 이 되도록 처짐량을 이분법으로 고른다.
    반환: (점 (segments+1, 3), 팽팽함 = 두 끝 사이 거리 / 호스 길이). 팽팽함이 1 을 넘으면 호스가 모자란 것.
    """
    p0, p3 = np.asarray(start, float), np.asarray(end, float)
    d0 = np.asarray(start_dir, float) / np.linalg.norm(start_dir)
    d3 = np.asarray(end_dir, float) / np.linalg.norm(end_dir)
    chord = float(np.linalg.norm(p3 - p0))
    arm = float(np.clip(0.25 * chord + 0.05, 0.05, 0.30))     # 연결구에서 곧게 나오는 정도
    fine = np.linspace(0.0, 1.0, 4 * segments + 1)
    down = np.array([0.0, 0.0, -1.0])

    def curve(sag: float, u: np.ndarray) -> np.ndarray:
        points = _bezier(p0, p0 + d0 * arm + down * sag, p3 + d3 * arm + down * sag, p3, u)
        return _keep_hose_outside(points, p, obstacles)

    low, high = 0.0, length_m
    if _polyline_length(curve(0.0, fine)) < length_m:
        for _ in range(30):
            mid = (low + high) / 2
            if _polyline_length(curve(mid, fine)) < length_m:
                low = mid
            else:
                high = mid
    return curve(low, np.linspace(0.0, 1.0, segments + 1)), chord / length_m


def _keep_hose_outside(points: np.ndarray, p: CleanParams, obstacles=()) -> np.ndarray:
    """
    호스 점을 받침 위로 올리고 장애물 캡슐 밖으로 민다 (양 끝 점은 연결구라 그대로).

    받침: 로봇 몸체 윗면. 가장자리 밖 HOSE_EDGE_ROUND_M 까지는 같은 높이로 받치고 그 뒤로는 HOSE_DRAPE_SLOPE 로
    낮아진다 → 호스가 모서리를 넘어 흘러내리고, 마디 직선이 모서리를 뚫지 않는다. 바닥 아래로도 내려가지 않는다.
    """
    points = points.copy()
    inner = points[1:-1]
    r = p.hose_radius_m
    hx, hy = p.deck_half_m
    for _ in range(HOSE_PUSH_PASSES if len(obstacles) else 1):
        _push_out_of_capsules(inner, obstacles)
        outside_deck = np.hypot(np.maximum(np.abs(inner[:, 0]) - hx, 0.0),
                                np.maximum(np.abs(inner[:, 1]) - hy, 0.0))
        support = np.maximum(np.full(len(inner), p.floor_z_m),
                             p.deck_top_m - HOSE_DRAPE_SLOPE * np.maximum(outside_deck - HOSE_EDGE_ROUND_M, 0.0))
        inner[:, 2] = np.maximum(inner[:, 2], support + r)
    points[1:-1] = inner
    return points


def smooth_hose(prev_points: Optional[np.ndarray], new_points: np.ndarray, dt_sec: float, tau_sec: float,
                p: CleanParams, obstacles=()) -> np.ndarray:
    """
    호스 모양을 시간으로 부드럽게 (호스가 몸체 모서리에 걸칠 때 처짐이 바뀌며 한두 프레임에 튀는 것을 막는다).

    새 모양 쪽으로 1 - exp(-dt/tau) 만큼만 옮기고, 양 끝은 연결구에 붙이고, 다시 받침·장애물 밖으로 민다
    (그래서 부드럽게 해도 팔·몸체를 뚫지 않는다). prev_points 가 없거나 점 수가 다르면 새 모양 그대로.
    """
    if prev_points is None or prev_points.shape != new_points.shape or tau_sec <= 0.0:
        return new_points
    alpha = 1.0 - math.exp(-max(dt_sec, 0.0) / tau_sec)
    blended = prev_points + (new_points - prev_points) * alpha
    blended[0], blended[-1] = new_points[0], new_points[-1]
    return _keep_hose_outside(blended, p, obstacles)


def holster_footprint_xy(p: CleanParams) -> tuple:
    """거치대가 차지하는 base_link xy 범위 ((x 최소, y 최소), (x 최대, y 최대)). 다른 물체와 겹침 확인용."""
    corners = []
    for _, size, pose in holster_parts(p):
        for sx in (-0.5, 0.5):
            for sy in (-0.5, 0.5):
                corners.append(pose[:2, 3] + pose[:2, :2] @ np.array([sx * size[0], sy * size[1]]))
    corners = np.array(corners)
    return tuple(corners.min(axis=0)), tuple(corners.max(axis=0))


def hose_capsule_clearance(points: np.ndarray, obstacles) -> float:
    """호스 중심선(마디 사이도 촘촘히)과 장애물 캡슐 표면 사이 최소 거리 (m, 음수면 뚫고 지나감)."""
    if not len(obstacles):
        return float('inf')
    dense = np.concatenate([a + (b - a) * np.linspace(0, 1, 5, endpoint=False)[:, None]
                            for a, b in zip(points[:-1], points[1:])] + [points[-1:]])
    dense = dense[3:-3]                              # 연결구 바로 옆은 흡입기 막대에 붙어 있어 뺀다
    worst = float('inf')
    for a, b, radius in obstacles:
        dist = np.linalg.norm(dense - _segment_closest(dense, a, b), axis=1) - radius
        worst = min(worst, float(dist.min()))
    return worst


def hose_ends(p: CleanParams, tool: np.ndarray) -> tuple:
    """도구 자세 tool(base_link) 일 때 (흡입구 끝, 흡입구 방향, 연결구 끝, 연결구 방향) (base_link)."""
    inlet, inlet_dir = deck_inlet(p)
    _, port_end, port_dir = hose_port_in_tool(p.tool)
    return inlet, inlet_dir, (tool @ np.append(port_end, 1.0))[:3], tool[:3, :3] @ port_dir


def hose_endpoints(model: ArmModel, plan: Plan, p: CleanParams, q, attached: bool) -> tuple:
    """계획상 (흡입구 끝, 흡입구 방향, 연결구 끝, 연결구 방향, 도구 자세) (base_link)."""
    tool = held_tool_pose(model, plan, q, attached)
    return (*hose_ends(p, tool), tool)


def hose_report(model: ArmModel, plan: Plan, p: CleanParams, samples: int = 300, segments: int = 28) -> dict:
    """
    경로 전체에서 호스를 그려 보고 모자라지 않은지, 팔·그리퍼·흡입기·거치대를 뚫고 지나가지 않는지 본다.

    반환: max_distance_m (흡입구 ↔ 연결구 최대 거리), tautness (최대 거리 / 호스 길이, 1 미만),
    paid_out_m (풀려 나온 길이 최소·최대), min_clearance_m (호스와 장애물 표면 최소 간격, 0 이상이어야 함),
    where (각 최악값이 나온 구간).
    """
    worst_dist, worst_gap, paid = 0.0, float('inf'), [float('inf'), 0.0]
    where_dist = where_gap = ''
    for t in np.linspace(0.0, plan.duration_sec, samples):
        q, seg = plan.sample(t)
        inlet, inlet_dir, port, port_dir, tool = hose_endpoints(model, plan, p, q, seg.tool_attached)
        dist = float(np.linalg.norm(port - inlet))
        if dist > worst_dist:
            worst_dist, where_dist = dist, seg.name
        length = hose_paid_out_m(inlet, port, p)
        paid = [min(paid[0], length), max(paid[1], length)]
        obstacles = hose_obstacles(model, q, tool, p)
        points, _ = hose_points(inlet, inlet_dir, port, port_dir, length, segments, p, obstacles)
        gap = hose_capsule_clearance(points, obstacles)
        if gap < worst_gap:
            worst_gap, where_gap = gap, seg.name
    return {'max_distance_m': worst_dist, 'tautness': worst_dist / p.hose_length_m, 'paid_out_m': tuple(paid),
            'min_clearance_m': worst_gap, 'where': where_dist, 'clearance_where': where_gap}


def segment_matrix(a, b) -> np.ndarray:
    """a → b 를 잇는 '높이 1, z 축, 가운데 원점' 원기둥의 자세 4x4 (z 열에 길이 배율이 들어간다)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    axis = b - a
    length = float(np.linalg.norm(axis))
    z = axis / length if length > 1e-9 else np.array([0.0, 0.0, 1.0])
    helper = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(helper, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    m = np.eye(4)
    m[:3, :3] = np.column_stack([x, y, z * max(length, 1e-6)])
    m[:3, 3] = (a + b) / 2
    return m
