"""
M0609 바닥 청소 데모용 계산 (Isaac 없이 numpy 만 사용).

main_robot.usd (Ridgeback + M0609 + RG2) 의 관절 값으로
  ① 팔 정기구학(FK) · 수치 역기구학(IK)
  ② '슬롯에서 액체 흡입기 꺼내기 → 앞 바닥 지그재그 청소 → 다시 꽂기' 경로
를 계산한다. 좌표는 모두 로봇 base_link 프레임 (x 앞, y 왼쪽, z 위, m).
Isaac 실행은 clean_floor_demo.py 가 이 모듈을 불러 쓴다.
"""
import math
from dataclasses import dataclass, field

import numpy as np


# ── 기본 변환 ──────────────────────────────────────────────
def quat_wxyz_to_rot(q) -> np.ndarray:
    """(w, x, y, z) 쿼터니언 → 3x3 회전 행렬."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot_to_quat_wxyz(r: np.ndarray) -> tuple:
    """3x3 회전 행렬 → (w, x, y, z)."""
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return (0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s)
    i = int(np.argmax(np.diag(r)))
    if i == 0:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        return ((r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s)
    if i == 1:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        return ((r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s)
    s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
    return ((r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s)


def make_pose(pos, quat_wxyz=(1.0, 0.0, 0.0, 0.0)) -> np.ndarray:
    """위치 + 쿼터니언 → 4x4."""
    t = np.eye(4)
    t[:3, :3] = quat_wxyz_to_rot(quat_wxyz)
    t[:3, 3] = [float(v) for v in pos]
    return t


def axis_rotation(axis: str, angle_rad: float) -> np.ndarray:
    """관절 축('X'|'Y'|'Z') 기준 회전 4x4."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    t = np.eye(4)
    if axis == 'X':
        t[1:3, 1:3] = [[c, -s], [s, c]]
    elif axis == 'Y':
        t[0, 0], t[0, 2], t[2, 0], t[2, 2] = c, s, -s, c
    else:
        t[:2, :2] = [[c, -s], [s, c]]
    return t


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
    """base_link 에 고정된 6축 팔. TCP = link_6 프레임에서 z 로 tcp_offset_m 앞 (손가락 사이)."""

    def __init__(self, mount: np.ndarray, joints: list, tcp_offset_m: float = 0.15):
        if len(joints) != 6:
            raise ValueError(f'관절 6개가 필요합니다 (받은 수: {len(joints)})')
        self.mount = mount                 # base_link → 팔 base_link
        self.joints = joints
        self.tcp = make_pose((0.0, 0.0, tcp_offset_m))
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


def rotation_vector(r: np.ndarray) -> np.ndarray:
    """회전 행렬 → 회전 벡터 (축 × 각도 rad). 외적 합 방식은 180° 뒤집힘을 오차 0 으로 보므로 쓰지 않는다."""
    cos_a = min(max((np.trace(r) - 1) / 2, -1.0), 1.0)
    angle = math.acos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    if angle > math.pi - 1e-4:
        # 180° 근처: 대각 성분에서 축을 구한다
        axis = np.sqrt(np.maximum((np.diag(r) + 1) / 2, 0.0))
        i = int(np.argmax(axis))
        for j in range(3):
            if j != i and r[i, j] + r[j, i] < 0:
                axis[j] = -axis[j]
        return axis / np.linalg.norm(axis) * angle
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / (2 * math.sin(angle))
    return axis * angle


# ── 청소 계획 ──────────────────────────────────────────────
@dataclass
class CleanParams:
    """청소 데모 설정. 좌표는 base_link 프레임 m (main_robot.usd 값 기준)."""

    slot_bottom_m: tuple = (-0.26, 0.11, 0.731)     # 액체 흡입기 슬롯 바닥 (dual_tool_holder + slot)
    tool_length_m: float = 0.62                      # 흡입기 전체 길이 (아래 흡입구 ~ 위 손잡이 끝)
    grasp_from_bottom_m: float = 0.57                # 손잡이 잡는 높이
    nozzle_radius_m: float = 0.05
    lift_m: float = 0.20                             # 슬롯에서 뽑을 때 올리는 높이 (슬롯 깊이 0.147 + 여유)
    approach_back_m: float = 0.12                    # 손잡이 잡기 전에 떨어져 있는 거리
    floor_z_m: float = -0.10                         # base_link 기준 바닥 높이 (/ridgeback 이 0.1 m 위)
    nozzle_gap_m: float = 0.01                       # 청소 중 흡입구와 바닥 사이
    deck_top_m: float = 0.716                        # 로봇 몸체 윗면 (그 위로만 도구가 지나가게)
    deck_half_m: tuple = (0.466, 0.395)              # 몸체 반폭 x, y
    area_x_m: tuple = (0.88, 1.12)                   # 청소 범위 (로봇 앞)
    area_y_m: tuple = (-0.20, 0.20)
    sweep_step_m: float = 0.07                       # 지그재그 줄 간격 (흡입구 지름보다 조금 작게)
    cart_speed_mps: float = 0.10
    joint_speed_rad_s: float = 0.6
    grip_dwell_sec: float = 1.5
    grip_up_sign: float = 1.0                        # 잡을 때 그리퍼 y 축이 위(+1)/아래(-1)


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
    tool_in_tcp: np.ndarray        # TCP → 도구(흡입구 바닥) 변환
    tool_rest: np.ndarray          # 슬롯에 꽂힌 도구 자세 (base_link 기준)
    worst_ik_error_m: float = 0.0
    starts: list = field(default_factory=list)

    def __post_init__(self):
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
    """수평으로 다가가 세워진 손잡이를 잡는 TCP 자세. z = 다가가는 방향, y = 위(또는 아래)."""
    z = np.array([approach_xy[0], approach_xy[1], 0.0])
    z /= np.linalg.norm(z)
    y = np.array([0.0, 0.0, up_sign])
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def tool_in_tcp_frame(p: CleanParams) -> np.ndarray:
    """TCP → 도구 바닥(흡입구) 변환. 도구 z 축(위) = TCP 의 y·up_sign."""
    t = np.eye(4)
    tool_z = np.array([0.0, p.grip_up_sign, 0.0])
    tool_x = np.array([0.0, 0.0, 1.0])
    t[:3, :3] = np.column_stack([tool_x, np.cross(tool_z, tool_x), tool_z])
    t[:3, 3] = -tool_z * p.grasp_from_bottom_m
    return t


class Planner:
    """IK 를 이어 풀면서 구간을 만든다."""

    def __init__(self, model: ArmModel, params: CleanParams):
        self.m, self.p = model, params
        self.arm_xy = model.mount[:2, 3]
        self.q = np.zeros(6)
        self.worst = 0.0

    def tcp_target(self, nozzle_xyz) -> np.ndarray:
        """흡입구가 nozzle_xyz 에 오도록 하는 TCP 자세 (도구는 수직, 팔 쪽에서 바깥으로 잡음)."""
        p = self.p
        nozzle = np.asarray(nozzle_xyz, float)
        approach = nozzle[:2] - self.arm_xy
        t = np.eye(4)
        t[:3, :3] = grasp_rotation(approach, p.grip_up_sign)
        t[:3, 3] = nozzle + np.array([0.0, 0.0, p.grasp_from_bottom_m])
        return t

    def solve(self, target: np.ndarray, seed=None, where: str = '') -> np.ndarray:
        start = self.q if seed is None else np.asarray(seed, float)
        q, pos_err, rot_err = self.m.ik(target, start)
        if pos_err > 2e-3 or rot_err > 0.02:
            # 이어 풀기가 국소해에 걸리면 주변 여러 시작값으로 다시 풀고, 지금 자세와 가장 가까운 해를 고른다
            rng = np.random.default_rng(0)
            best = None
            for _ in range(40):
                trial = start + rng.normal(0, 0.6, 6)
                cand, pe, re = self.m.ik(target, trial, iterations=200)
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
        dq = np.abs(np.asarray(q_goal) - self.q).max()
        # 중간 경유점을 넣어 두면 시각화·충돌 확인이 촘촘해진다 (관절 공간 직선 보간)
        n = max(int(dq / 0.05), 1)
        qs = np.array([self.q + (np.asarray(q_goal) - self.q) * k / n for k in range(n + 1)])
        total = max(dq / self.p.joint_speed_rad_s, 0.5)
        seg = Segment(name, qs, np.concatenate([[0.0], np.full(n, total / n)]), closed, attached)
        self.q = np.asarray(q_goal, float)
        return seg

    def line(self, name, nozzle_points, closed, attached, cleaning=False) -> Segment:
        """흡입구 기준 경유점들을 직선으로 잇는다 (2 cm 간격으로 IK)."""
        qs, dts = [self.q.copy()], [0.0]
        prev = None
        for point in nozzle_points:
            point = np.asarray(point, float)
            if prev is None:   # 지금 TCP 에서 흡입구 기준 점으로
                prev = self.m.fk(self.q)[:3, 3] - np.array([0.0, 0.0, self.p.grasp_from_bottom_m])
            dist = np.linalg.norm(point - prev)
            steps = max(int(dist / 0.02), 1)
            for k in range(1, steps + 1):
                qs.append(self.solve(self.tcp_target(prev + (point - prev) * k / steps), where=name))
                dts.append(dist / steps / self.p.cart_speed_mps)
            prev = point
        return Segment(name, np.array(qs), np.array(dts), closed, attached, cleaning)

    def dwell(self, name, closed, attached) -> Segment:
        return Segment(name, np.array([self.q, self.q]), np.array([0.0, self.p.grip_dwell_sec]), closed, attached)


def sweep_points(p: CleanParams, z: float) -> list:
    """청소 범위를 지그재그로 덮는 흡입구 경유점."""
    xs = np.arange(p.area_x_m[0], p.area_x_m[1] + 1e-6, p.sweep_step_m)
    points = []
    for i, x in enumerate(xs):
        ys = p.area_y_m if i % 2 == 0 else p.area_y_m[::-1]
        points += [(x, ys[0], z), (x, ys[1], z)]
    return points


def plan_cleaning(model: ArmModel, p: CleanParams, start_q=None) -> Plan:
    """슬롯에서 흡입기 꺼내기 → 앞 바닥 청소 → 꽂기 → 처음 자세."""
    pl = Planner(model, p)
    pl.q = np.zeros(6) if start_q is None else np.asarray(start_q, float)
    q_start = pl.q.copy()
    slot = np.asarray(p.slot_bottom_m, float)
    lifted = slot + [0, 0, p.lift_m]
    # 손잡이 앞 (팔 쪽으로 approach_back 만큼): 흡입구 기준 점으로 바꿔 쓴다
    back = slot[:2] - pl.arm_xy
    back = back / np.linalg.norm(back) * p.approach_back_m
    pre = slot - np.array([back[0], back[1], 0.0])
    # 도구가 몸체 위를 지날 때 흡입구 높이 (몸체 윗면 + 여유)
    travel_z = p.deck_top_m + 0.18
    front_x = p.area_x_m[0]
    clean_z = p.floor_z_m + p.nozzle_gap_m
    front_high = np.array([front_x, 0.0, travel_z])
    seed_back = np.array([math.atan2(back[1], back[0]), -0.3, 1.6, 0.0, 1.2, 0.0])

    segs = []
    q_pre = pl.solve(pl.tcp_target(pre), seed=_best_seed(pl, pre, seed_back))
    pl.q = q_start
    segs.append(pl.joint_move('잡을 준비', q_pre, False, False))
    segs.append(pl.line('손잡이로 다가가기', [slot], False, False))
    segs.append(pl.dwell('잡기', True, False))
    pull = pl.line('슬롯에서 뽑기', [lifted], True, True)
    segs.append(pull)
    # 몸체 위 높이를 유지하며 팔 기준으로 원호를 그려 앞으로 돌린다
    arc = _arc_points(pl.arm_xy, lifted[:2], front_high[:2], travel_z)
    carry = pl.line('앞으로 옮기기', [lifted + [0, 0, travel_z - lifted[2]]] + arc, True, True)
    segs.append(carry)
    # 높은 자세에서 바닥까지 직선으로 내리면 손목 특이점(joint_5 = 0)을 지나 손목이 확 돈다.
    # 그래서 바닥 위 hover 높이까지는 관절 공간에서 천천히 옮기고, 마지막만 직선으로 내린다
    hover = (front_x, p.area_y_m[0], clean_z + 0.15)
    q_hover = pl.solve(pl.tcp_target(hover), where='바닥 위')
    pl.q = carry.q[-1].copy()
    to_hover = pl.joint_move('바닥 위로 옮기기', q_hover, True, True)
    segs.append(to_hover)
    lower = pl.line('바닥으로 내리기', [(front_x, p.area_y_m[0], clean_z)], True, True)
    segs.append(lower)
    segs.append(pl.line('지그재그 청소', sweep_points(p, clean_z), True, True, cleaning=True))
    # 돌아올 때는 갈 때 경로를 거꾸로 밟는다 (팔 자세가 중간에 뒤집히지 않게)
    segs.append(pl.line('청소 시작점으로', [(front_x, p.area_y_m[0], clean_z)], True, True))
    segs.append(_reversed(lower, '들어 올리기'))
    segs.append(_reversed(to_hover, '몸체 위로 옮기기'))
    segs.append(_reversed(carry, '뒤로 옮기기'))
    segs.append(_reversed(pull, '슬롯에 꽂기'))
    pl.q = pull.q[0].copy()
    segs.append(pl.dwell('놓기', False, False))
    segs.append(pl.line('손 빼기', [pre], False, False))
    segs.append(pl.joint_move('처음 자세', q_start, False, False))

    rest = np.eye(4)
    rest[:3, 3] = slot
    return Plan(segs, tool_in_tcp_frame(p), rest, pl.worst)


def _reversed(seg: Segment, name: str) -> Segment:
    """구간을 거꾸로 (같은 경유점, 같은 속도)."""
    return Segment(name, seg.q[::-1].copy(), np.concatenate([[0.0], seg.dt[1:][::-1]]),
                   seg.gripper_closed, seg.tool_attached, seg.cleaning)


def _best_seed(pl: Planner, nozzle, base_seed) -> np.ndarray:
    """여러 시작값으로 풀어 보고 오차가 가장 작은 해를 시작값으로 쓴다."""
    best, best_err = base_seed, 1e9
    for j2 in (-0.6, -0.3, 0.0, 0.3):
        for j3 in (1.0, 1.6, 2.2):
            for j5 in (-1.2, 1.2):
                seed = base_seed.copy()
                seed[1], seed[2], seed[4] = j2, j3, j5
                q, pe, re = pl.m.ik(pl.tcp_target(nozzle), seed, iterations=150)
                if pe + re * 0.1 < best_err:
                    best, best_err = q, pe + re * 0.1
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


def nozzle_position(model: ArmModel, plan: Plan, q) -> np.ndarray:
    """현재 관절값에서 흡입구(도구 바닥) 위치 (base_link 기준)."""
    return (model.fk(q) @ plan.tool_in_tcp)[:3, 3]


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


def clearance_report(model: ArmModel, plan: Plan, p: CleanParams, samples: int = 600) -> dict:
    """경로를 따라 팔·도구가 로봇 몸체(상자) 안으로 들어가는지 대략 확인 (몸체 위 0.716 m 까지)."""
    worst_deck, worst_floor, where = 1e9, 1e9, ''
    hx, hy = p.deck_half_m
    for t in np.linspace(0, plan.duration_sec, samples):
        q, seg = plan.sample(t)
        frames = model.link_frames(q)
        pts = [f[:3, 3] for f in frames[2:]]           # link_2 이후 (팔 아래쪽은 몸체 위에 고정)
        if seg.tool_attached:
            tool = frames[-1] @ plan.tool_in_tcp
            pts += [tool[:3, 3] + tool[:3, 2] * s for s in np.linspace(0, p.tool_length_m, 8)]
        for pt in pts:
            inside_xy = abs(pt[0]) < hx + 0.03 and abs(pt[1]) < hy + 0.03
            if inside_xy:
                gap = pt[2] - p.deck_top_m
                if gap < worst_deck:
                    worst_deck, where = gap, seg.name
            worst_floor = min(worst_floor, pt[2] - p.floor_z_m)
    return {'deck_clearance_m': worst_deck, 'deck_where': where, 'floor_clearance_m': worst_floor}
