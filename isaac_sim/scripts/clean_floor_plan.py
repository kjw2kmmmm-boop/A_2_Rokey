"""
M0609 바닥 청소 데모용 계산 (Isaac 없이 numpy 만 사용).

main_robot.usd (Ridgeback + M0609 + 손) 의 관절 값으로. 손은 Allegro Hand (NVIDIA 에셋) 기준이고,
손의 관절·링크는 이름이 아니라 link_6 에 이어진 관절로 찾는다 (RG2 등 다른 손도 같은 방식으로 동작).
  ① 팔 정기구학(FK) · 수치 역기구학(IK)
  ② '슬롯에서 액체 흡입기 꺼내기 → 앞 바닥 지그재그 청소 → 다시 꽂기' 경로
를 계산한다. 좌표는 모두 로봇 base_link 프레임 (x 앞, y 왼쪽, z 위, m).
흡입기는 도킹 핀을 슬롯 컵에 꽂아 거꾸로(헤드가 위) 보관하고, 몸체 앞에서 손목을 돌려 헤드를 아래로 한다.
Isaac 실행은 clean_floor_demo.py 가 이 모듈을 불러 쓴다.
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
    """액체 흡입기 모양 (도구 프레임: 원점 = 바닥 헤드 밑면 가운데, z = 막대 방향, x = 헤드 폭 방향, m)."""

    head_size_m: tuple = (0.24, 0.07, 0.035)          # 바닥 헤드 폭(x)·앞뒤(y)·높이(z)
    neck_m: tuple = (0.022, 0.035, 0.085)            # 목 반지름, 시작·끝 높이
    wand_m: tuple = (0.016, 0.085, 0.50)             # 막대
    handle_m: tuple = (0.022, 0.50, 0.60)            # 손잡이 (그리퍼가 잡는 곳)
    peg_m: tuple = (0.036, 0.60, 0.70)               # 도킹 핀 (슬롯 컵 안쪽 반지름 0.045 에 꽂힘)
    mass_kg: float = 1.2
    # 호스 연결구: 손이 쥐는 곳(손잡이 0.50~0.60) 바로 아래 막대에서 +y 쪽으로 비스듬히 나온 짧은 관
    hose_port_height_m: float = 0.465                # 연결구 뿌리 높이 (막대 표면)
    hose_port_tilt_deg: float = 60.0                 # 연결구가 '막대 아래 방향'에서 +y 쪽으로 기운 각도
    hose_cuff_m: tuple = (0.019, 0.055)              # 연결구 관 반지름, 길이

    @property
    def length_m(self) -> float:
        return self.peg_m[2]

    @property
    def grasp_m(self) -> float:
        """손잡이 가운데 (도구 원점에서)."""
        return (self.handle_m[1] + self.handle_m[2]) / 2


@dataclass
class TankGeometry:
    """
    몸체 위 수거통 (빨아들인 액체가 모이는 통). 좌표는 base_link 프레임 m.

    슬롯 왼쪽 뒤에 둔다: 보관 자세에서 흡입기 연결구가 이쪽(-x, +y)을 향해 호스가 짧게 이어진다.
    호스는 통 안 자동 감김 릴에 감겨 있다가 필요한 만큼 풀려 나온다 (hose_paid_out_m).
    ⚠ 로봇 에셋의 홀더 배치는 확인하지 못했다. 홀더·다른 툴과 겹치면 center_xy_m 을 옮긴다.
    """

    center_xy_m: tuple = (-0.36, 0.28)
    radius_m: float = 0.065                          # 통 바깥 반지름
    height_m: float = 0.20                           # 통 높이 (뚜껑 제외)
    wall_m: float = 0.004
    lid_m: float = 0.025                             # 뚜껑 두께
    inlet_m: tuple = (0.02, 0.05)                    # 뚜껑 위 흡입구 관 반지름, 높이
    initial_level_m: float = 0.015                   # 처음부터 고여 있는 액체 높이

    def inner_area_m2(self) -> float:
        return math.pi * (self.radius_m - self.wall_m) ** 2

    def inner_height_m(self) -> float:
        return self.height_m - self.wall_m


@dataclass
class CleanParams:
    """청소 데모 설정. 좌표는 base_link 프레임 m (main_robot.usd 값 기준)."""

    slot_bottom_m: tuple = (-0.26, 0.11, 0.731)     # 액체 흡입기 슬롯 컵 바닥 (holder 0.716 + 0.015)
    slot_depth_m: float = 0.11                       # 컵 안쪽 깊이 (0.015 ~ 0.125)
    tool: ToolGeometry = field(default_factory=ToolGeometry)
    lift_m: float = 0.16                             # 핀을 컵에서 뽑는 높이 (핀 0.10 + 여유)
    approach_back_m: float = 0.12                    # 손잡이 잡기 전에 떨어져 있는 거리
    # 보관 자세에서 손잡이가 낮아(팔 바닥 위 0.17 m) 팔 쪽에서 곧장 다가가면 손목이 팔 몸에 붙는다.
    # 팔→슬롯 방향에서 45° 옆으로 틀어 다가간다 (그리퍼가 바깥쪽 +y 에 있어 옆 슬롯과도 멀다)
    storage_approach_deg: float = 45.0
    floor_z_m: float = -0.10                         # base_link 기준 바닥 높이 (/ridgeback 이 0.1 m 위)
    nozzle_gap_m: float = 0.005                      # 청소 중 헤드 밑면과 바닥 사이
    deck_top_m: float = 0.716                        # 로봇 몸체 윗면
    deck_half_m: tuple = (0.466, 0.395)              # 몸체 반폭 x, y
    carry_tcp_z_m: float = 1.06                      # 거꾸로 든 채 몸체 위를 지날 때 TCP 높이
    area_x_m: tuple = (0.88, 1.12)                   # 청소 범위 (헤드 가운데가 지나가는 범위)
    area_y_m: tuple = (-0.20, 0.20)
    sweep_step_m: float = 0.12                       # 지그재그 줄 간격 (헤드 폭 0.24 의 절반 → 겹쳐 지나감)
    cart_speed_mps: float = 0.10
    joint_speed_rad_s: float = 0.6
    grip_dwell_sec: float = 1.5
    grip_up_sign: float = 1.0                        # 헤드가 아래일 때 그리퍼 y 축이 위(+1)/아래(-1)
    tank: TankGeometry = field(default_factory=TankGeometry)
    hose_radius_m: float = 0.016                     # 호스 바깥 반지름
    hose_length_m: float = 2.1                       # 호스 전체 길이 (경로 전체 최대 거리 1.68 m 보다 길어야 끊기지 않는다)
    # 수거통 안 자동 감김 릴: 두 끝 거리 × 비율 + 여유 만큼만 풀려 나오고 나머지는 감겨 있다
    hose_slack_ratio: float = 1.15
    hose_slack_extra_m: float = 0.12

    @property
    def grasp_from_bottom_m(self) -> float:
        return self.tool.grasp_m


@dataclass
class Segment:
    """경로 한 구간: 관절 경유점과 각 경유점까지 걸리는 시간."""

    name: str
    q: np.ndarray                  # (N, 6) rad
    dt: np.ndarray                 # (N,) s, 앞 점에서 이 점까지
    gripper_closed: bool
    tool_attached: bool
    cleaning: bool = False


@dataclass
class Plan:
    """전체 경로. sample(t) 로 시각별 명령을 꺼낸다."""

    segments: list
    tool_in_tcp: np.ndarray        # TCP → 도구 원점(헤드 밑면) 변환
    tool_rest: np.ndarray          # 슬롯에 거꾸로 꽂힌 도구 자세 (base_link 기준)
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
        """시각 t 의 (q rad, 구간)."""
        t = min(max(t, 0.0), self.duration_sec)
        for start, seg in zip(self.starts, self.segments):
            end = start + float(seg.dt.sum())
            if t <= end or seg is self.segments[-1]:
                local = t - start
                cum = np.cumsum(seg.dt)
                i = int(np.searchsorted(cum, local))
                if i >= len(seg.q):
                    return seg.q[-1], seg
                prev_t = cum[i - 1] if i > 0 else 0.0
                span = seg.dt[i] if seg.dt[i] > 0 else 1.0
                k = min(max((local - prev_t) / span, 0.0), 1.0)
                k = k * k * (3 - 2 * k)     # 부드럽게 출발·정지
                q_prev = seg.q[i - 1] if i > 0 else seg.q[0]
                return q_prev + k * (seg.q[i] - q_prev), seg
        return self.segments[-1].q[-1], self.segments[-1]


def grasp_rotation(approach_xy, up_sign: float) -> np.ndarray:
    """수평으로 다가가 세워진 손잡이를 잡는 TCP 자세. z = 다가가는 방향, y = 위(+1)/아래(-1)."""
    z = np.array([approach_xy[0], approach_xy[1], 0.0])
    z /= np.linalg.norm(z)
    y = np.array([0.0, 0.0, up_sign])
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def tool_in_tcp_frame(p: CleanParams) -> np.ndarray:
    """TCP → 도구 원점 변환. 도구 z = TCP y·up_sign, 도구 x(헤드 폭) = TCP z(다가가는 방향)."""
    t = np.eye(4)
    tool_z = np.array([0.0, p.grip_up_sign, 0.0])
    tool_x = np.array([0.0, 0.0, 1.0])
    t[:3, :3] = np.column_stack([tool_x, np.cross(tool_z, tool_x), tool_z])
    t[:3, 3] = -tool_z * p.grasp_from_bottom_m
    return t


class Planner:
    """IK 를 이어 풀면서 구간을 만든다. 경유점은 '도구 원점(헤드 밑면)' 위치로 준다."""

    def __init__(self, model: ArmModel, params: CleanParams):
        """model: 팔 모델, params: 청소 설정."""
        self.m, self.p = model, params
        self.arm_xy = model.mount[:2, 3]
        self.q = np.zeros(6)
        self.worst = 0.0

    def tcp_target(self, origin_xyz, upright: bool = True, approach_xy=None, offset_deg: float = 0.0) -> np.ndarray:
        """
        도구 원점이 origin_xyz 에 오는 TCP 자세. upright = 헤드가 아래 (청소 자세), False = 거꾸로 (보관 자세).

        approach_xy 를 안 주면 '팔 축 → TCP' 방향을 offset_deg 만큼 돌린 방향으로 다가간다.
        """
        p = self.p
        tool_z = np.array([0.0, 0.0, 1.0 if upright else -1.0])
        tcp_pos = np.asarray(origin_xyz, float) + tool_z * p.grasp_from_bottom_m
        if approach_xy is None:
            radial = tcp_pos[:2] - self.arm_xy
            a = math.atan2(radial[1], radial[0]) + math.radians(offset_deg)
            approach = np.array([math.cos(a), math.sin(a)])
        else:
            approach = np.asarray(approach_xy, float)
        t = np.eye(4)
        t[:3, :3] = grasp_rotation(approach, p.grip_up_sign * (1.0 if upright else -1.0))
        t[:3, 3] = tcp_pos
        return t

    def origin_now(self, upright: bool) -> np.ndarray:
        """지금 관절값에서 도구 원점 (도구가 수직이라고 보고)."""
        sign = 1.0 if upright else -1.0
        return self.m.fk(self.q)[:3, 3] - np.array([0.0, 0.0, sign * self.p.grasp_from_bottom_m])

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
        """관절 공간 직선 보간 (경유점을 촘촘히 넣어 둔다)."""
        q_goal = np.asarray(q_goal, float)
        dq = np.abs(q_goal - self.q).max()
        n = max(int(dq / 0.05), 1)
        qs = np.array([self.q + (q_goal - self.q) * k / n for k in range(n + 1)])
        total = max(dq / self.p.joint_speed_rad_s, 0.5)
        seg = Segment(name, qs, np.concatenate([[0.0], np.full(n, total / n)]), closed, attached)
        self.q = q_goal.copy()
        return seg

    def line(self, name, points, closed, attached, upright=True, cleaning=False, approach_xy=None,
             offset_deg: float = 0.0) -> Segment:
        """도구 원점 경유점들을 직선으로 잇는다 (2 cm 간격으로 IK)."""
        qs, dts = [self.q.copy()], [0.0]
        prev = self.origin_now(upright)
        for point in points:
            point = np.asarray(point, float)
            dist = np.linalg.norm(point - prev)
            steps = max(int(dist / 0.02), 1)
            for k in range(1, steps + 1):
                target = self.tcp_target(prev + (point - prev) * k / steps, upright, approach_xy, offset_deg)
                qs.append(self.solve(target, where=name))
                dts.append(dist / steps / self.p.cart_speed_mps)
            prev = point
        return Segment(name, np.array(qs), np.array(dts), closed, attached, cleaning)

    def dwell(self, name, closed, attached) -> Segment:
        """제자리에서 기다림 (그리퍼 여닫기)."""
        return Segment(name, np.array([self.q, self.q]), np.array([0.0, self.p.grip_dwell_sec]), closed, attached)


def sweep_points(p: CleanParams, z: float) -> list:
    """청소 범위를 지그재그로 덮는 도구 원점 경유점."""
    xs = np.arange(p.area_x_m[0], p.area_x_m[1] + 1e-6, p.sweep_step_m)
    points = []
    for i, x in enumerate(xs):
        ys = p.area_y_m if i % 2 == 0 else p.area_y_m[::-1]
        points += [(x, ys[0], z), (x, ys[1], z)]
    return points


def rest_pose(p: CleanParams) -> np.ndarray:
    """슬롯에 거꾸로 꽂힌 도구 자세: 핀 끝이 컵 바닥 2 mm 위, 헤드가 위, 헤드 폭은 팔 쪽을 향함."""
    slot = np.asarray(p.slot_bottom_m, float)
    t = np.eye(4)
    # 헤드 폭 방향 = 그리퍼가 다가가는 방향 (팔→슬롯에서 storage_approach_deg 만큼 튼 방향). 잡을 때 도구가 돌지 않게
    radial = slot[:2] - default_mount()[:2, 3]
    ang = math.atan2(radial[1], radial[0]) + math.radians(p.storage_approach_deg)
    tool_x = np.array([math.cos(ang), math.sin(ang), 0.0])
    tool_z = np.array([0.0, 0.0, -1.0])
    t[:3, :3] = np.column_stack([tool_x, np.cross(tool_z, tool_x), tool_z])
    t[:3, 3] = slot + [0.0, 0.0, p.tool.length_m + 0.002]
    return t


def plan_cleaning(model: ArmModel, p: CleanParams, start_q=None) -> Plan:
    """슬롯에서 흡입기 뽑기 → 앞에서 뒤집기 → 바닥 청소 → 되돌아와 꽂기 → 처음 자세."""
    pl = Planner(model, p)
    pl.q = np.zeros(6) if start_q is None else np.asarray(start_q, float)
    q_start = pl.q.copy()
    rest = rest_pose(p)
    origin_rest = rest[:3, 3]
    tcp_rest = origin_rest + [0.0, 0.0, -p.grasp_from_bottom_m]
    radial = tcp_rest[:2] - pl.arm_xy
    ang = math.atan2(radial[1], radial[0]) + math.radians(p.storage_approach_deg)
    approach = np.array([math.cos(ang), math.sin(ang)])
    back = approach * p.approach_back_m
    pre = origin_rest - [back[0], back[1], 0.0]
    lifted = origin_rest + [0.0, 0.0, p.lift_m]
    carry_origin_z = p.carry_tcp_z_m + p.grasp_from_bottom_m          # 거꾸로일 때 원점은 TCP 위
    front_x = p.area_x_m[0]
    clean_z = p.floor_z_m + p.nozzle_gap_m
    seed_back = np.array([math.atan2(back[1], back[0]), -0.3, 1.6, 0.0, 1.2, 0.0])

    segs = []
    q_pre = pl.solve(pl.tcp_target(pre, upright=False, approach_xy=approach),
                     seed=_best_seed(pl, pl.tcp_target(pre, upright=False, approach_xy=approach), seed_back),
                     where='잡을 준비')
    pl.q = q_start
    segs.append(pl.joint_move('잡을 준비', q_pre, False, False))
    segs.append(pl.line('손잡이로 다가가기', [origin_rest], False, False, upright=False, approach_xy=approach))
    segs.append(pl.dwell('잡기', True, False))
    pull = pl.line('슬롯에서 뽑기', [lifted, lifted + [0, 0, carry_origin_z - lifted[2]]], True, True,
                   upright=False, approach_xy=approach)
    segs.append(pull)
    # 몸체 위를 거꾸로 든 채 원호로 돌아 앞쪽 바깥(몸체 밖)으로 간다
    # 원호를 직선 경로로 이어 풀면 중간에 관절 3 한계(±150°)에 걸려 팔 자세를 바꿔야 한다.
    # 그래서 앞쪽 자세만 풀고 관절 공간에서 고르게 돌린다 (몸체와의 간격은 clearance_report 로 확인)
    front_origin = np.array([front_x, 0.0, carry_origin_z])
    q_front = _closest_solution(pl, pl.tcp_target(front_origin, upright=False, offset_deg=p.storage_approach_deg))
    carry = pl.joint_move('앞으로 옮기기', q_front, True, True)
    segs.append(carry)
    # 몸체 밖에서 손목(joint_6)만 180° 돌려 헤드를 아래로 (TCP 는 그대로)
    q_flip = pl.q.copy()
    q_flip[5] += -math.pi if q_flip[5] > 0 else math.pi
    flip = pl.joint_move('흡입기 뒤집기', q_flip, True, True)
    segs.append(flip)
    # 바닥 위(hover)까지는 관절 공간으로 (직선으로 내리면 손목 특이점을 지난다), 마지막만 직선
    hover = (front_x, p.area_y_m[0], clean_z + 0.15)
    q_hover = pl.solve(pl.tcp_target(hover), where='바닥 위')
    pl.q = q_flip.copy()
    to_hover = pl.joint_move('바닥 위로 옮기기', q_hover, True, True)
    segs.append(to_hover)
    lower = pl.line('바닥으로 내리기', [(front_x, p.area_y_m[0], clean_z)], True, True)
    segs.append(lower)
    sweep = sweep_points(p, clean_z)
    segs.append(pl.line('지그재그 청소', sweep, True, True, cleaning=True))
    segs.append(pl.line('청소 시작점으로', [(front_x, p.area_y_m[0], clean_z)], True, True))
    # 돌아올 때는 갈 때 경로를 거꾸로 밟는다 (팔 자세가 중간에 뒤집히지 않게)
    for seg, name in ((lower, '들어 올리기'), (to_hover, '몸체 앞 위로'), (flip, '흡입기 다시 뒤집기'),
                      (carry, '뒤로 옮기기'), (pull, '슬롯에 꽂기')):
        segs.append(_reversed(seg, name))
    pl.q = pull.q[0].copy()
    segs.append(pl.dwell('놓기', False, False))
    segs.append(pl.line('손 빼기', [pre], False, False, upright=False, approach_xy=approach))
    segs.append(pl.joint_move('처음 자세', q_start, False, False))
    return Plan(segs, tool_in_tcp_frame(p), rest, pl.worst)


def _reversed(seg: Segment, name: str) -> Segment:
    """구간을 거꾸로 (같은 경유점, 같은 속도)."""
    return Segment(name, seg.q[::-1].copy(), np.concatenate([[0.0], seg.dt[1:][::-1]]),
                   seg.gripper_closed, seg.tool_attached, seg.cleaning)


def _best_seed(pl: Planner, target: np.ndarray, base_seed) -> np.ndarray:
    """여러 시작값으로 풀어 보고 오차가 가장 작은 해를 시작값으로 쓴다."""
    best, best_err = base_seed, 1e9
    for j2 in (-0.6, -0.3, 0.0, 0.3):
        for j3 in (1.0, 1.6, 2.2):
            for j5 in (-1.2, 1.2):
                seed = np.array(base_seed, float)
                seed[1], seed[2], seed[4] = j2, j3, j5
                q, pe, re = pl.m.ik(target, seed, iterations=150)
                if pe + re * 0.1 < best_err:
                    best, best_err = q, pe + re * 0.1
    return best


def _closest_solution(pl: Planner, target: np.ndarray) -> np.ndarray:
    """여러 시작값으로 IK 를 풀어, 지금 자세에서 관절 변화가 가장 작은 해."""
    best, best_cost = None, 1e9
    for j1 in np.linspace(-math.pi, math.pi, 8, endpoint=False):
        for j2 in (-0.6, 0.2, 0.9):
            for j3 in (0.8, 1.6, 2.3):
                for j5 in (-1.4, 1.4):
                    q, pe, re = pl.m.ik(target, [j1, j2, j3, pl.q[3], j5, pl.q[5]], iterations=120)
                    if pe < 1e-3 and re < 0.01:
                        # 관절 1·4·6 은 ±2π 같은 자세라 가까운 쪽으로 맞춘다
                        for i in (0, 3, 5):
                            while q[i] - pl.q[i] > math.pi and q[i] - 2 * math.pi >= pl.m.lower[i]:
                                q[i] -= 2 * math.pi
                            while pl.q[i] - q[i] > math.pi and q[i] + 2 * math.pi <= pl.m.upper[i]:
                                q[i] += 2 * math.pi
                        cost = np.abs(q - pl.q).sum()
                        if cost < best_cost:
                            best, best_cost = q, cost
    if best is None:
        raise RuntimeError(f'IK 실패: 목표 {np.round(target[:3, 3], 3)} 에 닿는 자세가 없습니다')
    pl.worst = max(pl.worst, pl.m.ik(target, best, iterations=1)[1])
    return best


def _arc_points(center_xy, from_xy, to_xy, z, step_rad: float = 0.12) -> list:
    """팔 축을 중심으로 from → to 방향으로 도는 원호 (반지름은 두 점 사이를 보간)."""
    a0 = math.atan2(from_xy[1] - center_xy[1], from_xy[0] - center_xy[0])
    a1 = math.atan2(to_xy[1] - center_xy[1], to_xy[0] - center_xy[0])
    da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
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
    """충돌 확인용 도구 표면 점들 (축 위 + 헤드 네 모서리)."""
    pts = [tool[:3, 3] + tool[:3, 2] * s for s in np.linspace(0, geom.length_m, 10)]
    hx, hy, hz = geom.head_size_m
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (0.0, hz):
                pts.append((tool @ np.array([sx * hx / 2, sy * hy / 2, sz, 1.0]))[:3])
    return pts


def clearance_report(model: ArmModel, plan: Plan, p: CleanParams, samples: int = 800) -> dict:
    """경로를 따라 팔·도구가 로봇 몸체(상자) 안이나 바닥 밑으로 들어가는지 대략 확인."""
    worst_deck, worst_floor, where_deck, where_floor = 1e9, 1e9, '', ''
    hx, hy = p.deck_half_m
    slot_xy = np.asarray(p.slot_bottom_m[:2])
    for t in np.linspace(0, plan.duration_sec, samples):
        q, seg = plan.sample(t)
        frames = model.link_frames(q)
        pts = [f[:3, 3] for f in frames[2:]]           # link_2 이후 (팔 아래쪽은 몸체 위에 고정)
        attached = seg.tool_attached or seg.name in ('잡기', '놓기')
        if attached:
            pts += tool_sample_points(tool_pose(model, plan, q), p.tool)
        for pt in pts:
            if abs(pt[0]) < hx + 0.03 and abs(pt[1]) < hy + 0.03:
                in_slot = np.linalg.norm(pt[:2] - slot_xy) < 0.045 and attached
                gap = pt[2] - (p.slot_bottom_m[2] if in_slot else p.deck_top_m)
                if gap < worst_deck:
                    worst_deck, where_deck = gap, seg.name
            if pt[2] - p.floor_z_m < worst_floor:
                worst_floor, where_floor = pt[2] - p.floor_z_m, seg.name
    return {'deck_clearance_m': worst_deck, 'deck_where': where_deck,
            'floor_clearance_m': worst_floor, 'floor_where': where_floor}


# ── 호스·수거통 (보이기만 하는 모양, 물리 없음) ───────────────
def hose_port_in_tool(geom: ToolGeometry) -> tuple:
    """
    도구 프레임에서 호스 연결구. 반환: (뿌리 점, 끝 점, 바깥 방향 단위벡터).

    호스는 끝 점에서 바깥 방향으로 나간다. 연결구 관은 뿌리 → 끝.
    """
    tilt = math.radians(geom.hose_port_tilt_deg)
    direction = np.array([0.0, math.sin(tilt), -math.cos(tilt)])
    root = np.array([0.0, geom.wand_m[0], geom.hose_port_height_m])
    return root, root + direction * geom.hose_cuff_m[1], direction


def tank_inlet(p: CleanParams) -> tuple:
    """수거통 흡입구 관 끝 (base_link) 과 호스가 나가는 방향 (위)."""
    t = p.tank
    top = p.deck_top_m + t.height_m + t.lid_m + t.inlet_m[1]
    return np.array([t.center_xy_m[0], t.center_xy_m[1], top]), np.array([0.0, 0.0, 1.0])


HOSE_DRAPE_SLOPE = 2.5   # 몸체 모서리에서 흘러내리는 기울기 (밖으로 1 m 당 내려가는 높이)
HOSE_EDGE_ROUND_M = 0.05  # 모서리 바깥 이만큼은 몸체 높이로 받친다 (호스 마디가 모서리를 가로질러 뚫지 않게)


def hose_paid_out_m(start, end, p: CleanParams) -> float:
    """릴에서 풀려 나온 호스 길이: 두 끝 거리에 여유를 더하되 호스 전체 길이를 넘지 않는다."""
    chord = float(np.linalg.norm(np.asarray(end, float) - np.asarray(start, float)))
    return min(p.hose_length_m, chord * p.hose_slack_ratio + p.hose_slack_extra_m)


def _bezier(p0, p1, p2, p3, u: np.ndarray) -> np.ndarray:
    u = u[:, None]
    return (1 - u) ** 3 * p0 + 3 * (1 - u) ** 2 * u * p1 + 3 * (1 - u) * u ** 2 * p2 + u ** 3 * p3


def _polyline_length(points: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def hose_points(start, start_dir, end, end_dir, length_m: float, segments: int, p: CleanParams) -> tuple:
    """
    길이가 정해진 호스 모양 (양 끝 방향을 따라 나온 뒤 중력으로 처진 3차 베지어 곡선).

    로봇 몸체 윗면·수거통·바닥 아래로 들어간 점은 그 위로 올린다 (얹혀 흘러내리는 모양, _keep_hose_outside).
    이렇게 맞춘 뒤의 곡선 길이가 length_m 이 되도록 처짐량을 이분법으로 고른다.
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
        return _keep_hose_outside(points, p)

    low, high = 0.0, length_m
    if _polyline_length(curve(0.0, fine)) < length_m:
        for _ in range(40):
            mid = (low + high) / 2
            if _polyline_length(curve(mid, fine)) < length_m:
                low = mid
            else:
                high = mid
    return curve(low, np.linspace(0.0, 1.0, segments + 1)), chord / length_m


def _keep_hose_outside(points: np.ndarray, p: CleanParams) -> np.ndarray:
    """
    호스 점을 받침 높이 위로 올린다 (양 끝 점은 연결구라 그대로).

    받침: 로봇 몸체 윗면과 수거통 뚜껑. 둘 다 가장자리 밖 HOSE_EDGE_ROUND_M 까지는 같은 높이로 받치고
    그 뒤로는 HOSE_DRAPE_SLOPE 로 낮아진다 → 호스가 모서리를 넘어 흘러내리고, 마디 직선이 모서리를 뚫지 않는다.
    """
    points = points.copy()
    inner = points[1:-1]
    r = p.hose_radius_m
    hx, hy = p.deck_half_m
    outside_deck = np.hypot(np.maximum(np.abs(inner[:, 0]) - hx, 0.0), np.maximum(np.abs(inner[:, 1]) - hy, 0.0))
    tank = p.tank
    tank_top = p.deck_top_m + tank.height_m + tank.lid_m
    tank_dist = np.linalg.norm(inner[:, :2] - np.asarray(tank.center_xy_m, float), axis=1)
    outside_tank = np.maximum(tank_dist - tank.radius_m, 0.0)
    support = np.maximum.reduce([
        np.full(len(inner), p.floor_z_m),
        p.deck_top_m - HOSE_DRAPE_SLOPE * np.maximum(outside_deck - HOSE_EDGE_ROUND_M, 0.0),
        tank_top - HOSE_DRAPE_SLOPE * np.maximum(outside_tank - HOSE_EDGE_ROUND_M, 0.0),
    ])
    inner[:, 2] = np.maximum(inner[:, 2], support + r)
    points[1:-1] = inner
    return points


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


def tank_level_m(collected_m3: float, tank: TankGeometry) -> float:
    """빨아들인 부피 → 통 안 액체 높이 (처음 고인 높이 포함, 통 안쪽 높이를 넘지 않음)."""
    level = tank.initial_level_m + max(collected_m3, 0.0) / tank.inner_area_m2()
    return min(level, tank.inner_height_m())


def held_tool_pose(model: ArmModel, plan: Plan, q, attached: bool) -> np.ndarray:
    """지금 도구 자세 (base_link): 잡고 있으면 손을 따라가고, 아니면 슬롯 보관 자세."""
    return tool_pose(model, plan, q) if attached else plan.tool_rest


def hose_report(model: ArmModel, plan: Plan, p: CleanParams, samples: int = 600) -> dict:
    """
    경로 전체에서 수거통 흡입구 ↔ 흡입기 연결구 거리를 재서 호스가 모자라지 않은지 본다.

    잡고 있는 구간(tool_attached)뿐 아니라 '잡기'·'놓기' 같은 경계도 포함하려고 두 경우를 다 잰다.
    반환: {'max_distance_m', 'where', 'tautness'} (tautness = 최대 거리 / 호스 길이, 1 미만이어야 한다)
    """
    inlet, _ = tank_inlet(p)
    _, port_end, _ = hose_port_in_tool(p.tool)
    worst, where = 0.0, ''
    for t in np.linspace(0.0, plan.duration_sec, samples):
        q, seg = plan.sample(t)
        for attached in {seg.tool_attached, seg.name in ('잡기', '놓기')}:
            port = (held_tool_pose(model, plan, q, attached) @ np.append(port_end, 1.0))[:3]
            dist = float(np.linalg.norm(port - inlet))
            if dist > worst:
                worst, where = dist, seg.name
    return {'max_distance_m': worst, 'where': where, 'tautness': worst / p.hose_length_m}


def tank_clearance(model: ArmModel, plan: Plan, p: CleanParams, samples: int = 600) -> dict:
    """팔 링크·도구 표면 점이 수거통(원기둥, 흡입구 포함)에 가장 가까이 가는 거리 (음수면 겹침)."""
    t_geo = p.tank
    center = np.asarray(t_geo.center_xy_m, float)
    top = tank_inlet(p)[0][2]
    worst, where = 1e9, ''
    for t in np.linspace(0.0, plan.duration_sec, samples):
        q, seg = plan.sample(t)
        pts = [f[:3, 3] for f in model.link_frames(q)[2:]]
        pts += tool_sample_points(held_tool_pose(model, plan, q, seg.tool_attached), p.tool)
        for pt in pts:
            radial = float(np.linalg.norm(pt[:2] - center)) - t_geo.radius_m
            above = pt[2] - top
            gap = max(radial, above) if radial < 0 or above < 0 else math.hypot(radial, above)
            if gap < worst:
                worst, where = gap, seg.name
    return {'tank_clearance_m': worst, 'tank_where': where}
