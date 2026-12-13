"""
M0609 팔 동역학 확인 (순수 numpy, ROS 없음).

기하학(관절 각도·충돌)만 보는 m0609_kinematics / leak_inspect_plan / valve_close_plan 은 그대로 두고,
그 결과 경로가 '실제로 힘이 되는지'를 따로 확인한다.

- 관절 토크: 중력 + 관성(가속) + 원심·코리올리 (재귀 뉴턴-오일러, RNEA). 링크 질량·무게중심·관성은
  ridgeback_m0609.usd 에서 읽은 값이고, 그리퍼·카메라·브래킷은 link_6 에 붙은 한 덩어리로 합쳤다.
- 시간 계획: 경유점마다 멈추는 사다리꼴 속도 (관절별 속도·가속 한계, 모든 관절이 같이 출발·도착).
- 판정: 매 시점 토크 / 토크 한계 ≤ max_torque_ratio, 그리고 바닥 반력 중심(CoP)이 몸체 발자국 안.

좌표는 모두 base_link 기준 (x 앞, y 왼쪽, z 위), 단위 SI (kg, m, s, rad, N, N·m). 바닥은 수평이라고 본다.
"""

from dataclasses import dataclass, field
import math
from typing import Optional, Sequence

import numpy as np

from solvent.arm.m0609_kinematics import ArmModel

GRAVITY_MPS2 = 9.80665
SAMPLES_PER_SEGMENT = 40                # 구간마다 토크를 확인하는 시점 수
MIN_SEGMENT_TIME_S = 1e-3


@dataclass
class LinkInertia:
    """링크 하나의 질량 특성. com_m·inertia 는 그 링크 프레임 기준 (inertia 는 무게중심에 대한 3x3)."""

    mass_kg: float
    com_m: tuple
    inertia_kgm2: tuple                 # (Ixx, Iyy, Izz, Ixy, Ixz, Iyz)

    def matrix(self) -> np.ndarray:
        """관성 3x3."""
        ixx, iyy, izz, ixy, ixz, iyz = self.inertia_kgm2
        return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], float)


def default_m0609_inertias() -> list:
    """
    link_1 .. link_6 질량 특성.

    값: ridgeback_m0609.usd physics:mass / centerOfMass / diagonalInertia / principalAxes.

    link_6 에는 RG2 그리퍼·D455·브래킷·퀵체인저(합 1.125 kg)를 합쳐 두었다.
    """
    return [
        LinkInertia(5.02, (7.2e-05, 0.036227, -0.003417),
                    (0.026195, 0.016899, 0.022944, 2.39e-05, -1.33e-05, -0.00072)),
        LinkInertia(8.04, (0.20447, 2.6e-05, 0.16005),
                    (0.026743, 0.30084, 0.29898, -0.000195, -0.000587, -6.8e-06)),
        LinkInertia(3.60, (-2.2e-05, -0.006867, 0.043445),
                    (0.018342, 0.018239, 0.01326, 1.13e-05, -4.5e-06, -0.000992)),
        LinkInertia(3.57, (4.0e-05, 0.097079, -0.10981),
                    (0.08035, 0.066005, 0.029763, -4.6e-06, -8.2e-06, -0.028996)),
        LinkInertia(2.83, (-6.8e-05, 0.003827, 0.031969),
                    (0.014275, 0.012569, 0.008532, 2.2e-05, 3.3e-06, 0.000451)),
        combine_inertias([
            LinkInertia(1.16, (-3.0e-05, -4.5e-05, -0.0539),
                        (0.008023, 0.005399, 0.005391, 1.4e-06, 6.4e-06, 7.5e-06)),
            LinkInertia(1.1253, (0.00016, 0.00279, 0.07634),
                        (0.002996, 0.003275, 0.001038, 4.0e-06, 1.9e-06, 0.000147)),
        ]),
    ]


def combine_inertias(parts: Sequence[LinkInertia]) -> LinkInertia:
    """같은 프레임의 질량 특성 여러 개를 하나로 (평행축 정리). 질량 합이 0 이면 ValueError."""
    mass = sum(p.mass_kg for p in parts)
    if mass <= 0.0:
        raise ValueError('질량 합이 0 입니다')
    com = sum(p.mass_kg * np.asarray(p.com_m, float) for p in parts) / mass
    total = np.zeros((3, 3))
    for p in parts:
        d = np.asarray(p.com_m, float) - com
        total += p.matrix() + p.mass_kg * (d @ d * np.eye(3) - np.outer(d, d))
    packed = (total[0, 0], total[1, 1], total[2, 2], total[0, 1], total[0, 2], total[1, 2])
    return LinkInertia(float(mass), tuple(com.tolist()), packed)


def point_mass(mass_kg: float, com_m: Sequence[float]) -> LinkInertia:
    """점 질량 (들고 있는 도구·물체를 간단히 볼 때)."""
    return LinkInertia(float(mass_kg), tuple(float(v) for v in com_m), (0.0,) * 6)


@dataclass
class DynamicsLimits:
    """관절 한계와 판정 기준 (config/arm_dynamics.yaml 과 같은 이름)."""

    joint_effort_limits_nm: list = field(
        default_factory=lambda: [163.0, 163.0, 96.0, 50.0, 50.0, 50.0])
    joint_velocity_limits_dps: list = field(
        default_factory=lambda: [150.0, 150.0, 180.0, 225.0, 225.0, 225.0])
    joint_accel_limits_dps2: list = field(           # 가정값 (에셋에 없음)
        default_factory=lambda: [100.0, 100.0, 120.0, 150.0, 150.0, 150.0])
    velocity_scale: float = 0.5         # 속도 한계의 이 비율로만 움직인다
    accel_scale: float = 0.5            # 가속 한계의 이 비율로만
    max_torque_ratio: float = 0.8       # 토크 / 한계 가 이 값을 넘으면 실패 (모델 오차 여유)
    base_mass_kg: float = 175.0         # 몸체(Ridgeback) 질량
    base_com_m: list = field(default_factory=lambda: [0.0, 0.0, 0.25])   # 몸체 무게중심 (가정값)
    body_half_m: list = field(default_factory=lambda: [0.466, 0.395])    # 발자국 반 크기
    floor_z_m: float = -0.026           # base_link 기준 바닥 높이
    min_support_margin_m: float = 0.05  # 반력 중심이 발자국 끝에서 이만큼 안쪽이어야

    @classmethod
    def from_dict(cls, values: dict) -> 'DynamicsLimits':
        """YAML 에서 읽은 dict → 검증한 DynamicsLimits. 모르는 키는 ValueError (오타 방지)."""
        unknown = set(values) - set(cls.__dataclass_fields__)
        if unknown:
            raise ValueError(f'모르는 설정: {sorted(unknown)}')
        limits = cls(**values)
        limits.validate()
        return limits

    def validate(self) -> None:
        """범위를 벗어나면 ValueError."""
        for name in ('joint_effort_limits_nm', 'joint_velocity_limits_dps',
                     'joint_accel_limits_dps2'):
            values = getattr(self, name)
            if len(values) != 6 or min(values) <= 0:
                raise ValueError(f'{name} 는 0 보다 큰 값 6개여야 합니다: {values}')
        for name in ('velocity_scale', 'accel_scale', 'max_torque_ratio'):
            if not 0.0 < getattr(self, name) <= 1.0:
                raise ValueError(f'{name} 는 0 초과 1 이하여야 합니다')
        if self.base_mass_kg <= 0 or len(self.base_com_m) != 3 or len(self.body_half_m) != 2:
            raise ValueError('base_mass_kg > 0, base_com_m 3개, body_half_m 2개가 필요합니다')


class ArmDynamics:
    """ArmModel(관절 위치) + 링크 질량 특성 → 관절 토크, 팔이 몸체에 주는 힘."""

    def __init__(self, model: ArmModel, links: Optional[list] = None,
                 payload: Optional[LinkInertia] = None):
        """payload: link_6 에 더 붙는 것 (청소 도구 등, link_6 프레임 기준). 없으면 기본 그리퍼·카메라만."""
        self.model = model
        links = list(links) if links is not None else default_m0609_inertias()
        if len(links) != 6:
            raise ValueError(f'링크 6개의 질량 특성이 필요합니다 (받은 수: {len(links)})')
        if payload is not None and payload.mass_kg > 0:
            links[5] = combine_inertias([links[5], payload])
        self.links = links

    def _forward(self, q, qd, qdd, gravity: bool):
        frames = self.model.link_frames(q)[1:7]
        g = np.array([0.0, 0.0, GRAVITY_MPS2 if gravity else 0.0])
        omega, alpha, acc_origin = np.zeros(3), np.zeros(3), g.copy()   # 중력을 '위로 가속'으로 넣는 방법
        prev_origin = frames[0][:3, 3]
        out = []
        for i, frame in enumerate(frames):
            origin, axis, rot = frame[:3, 3], frame[:3, 2], frame[:3, :3]
            arm = origin - prev_origin
            acc_origin = acc_origin + np.cross(alpha, arm) + np.cross(omega, np.cross(omega, arm))
            alpha = alpha + axis * qdd[i] + np.cross(omega, axis * qd[i])
            omega = omega + axis * qd[i]
            link = self.links[i]
            com = rot @ np.asarray(link.com_m, float)
            acc_com = acc_origin + np.cross(alpha, com) + np.cross(omega, np.cross(omega, com))
            inertia = rot @ link.matrix() @ rot.T
            out.append((origin, axis, com, link.mass_kg * acc_com,
                        inertia @ alpha + np.cross(omega, inertia @ omega)))
            prev_origin = origin
        return out

    def joint_wrenches(self, q: Sequence[float], qd: Optional[Sequence[float]] = None,
                       qdd: Optional[Sequence[float]] = None, gravity: bool = True) -> tuple:
        """
        재귀 뉴턴-오일러. 반환: (관절 토크 N·m 6개, 몸체가 link_1 에 주는 힘 N, 그 모멘트 N·m (joint_1 원점 기준)).

        qd·qdd 가 없으면 0 (정지 자세).
        """
        q = np.asarray(q, float)
        qd = np.zeros(6) if qd is None else np.asarray(qd, float)
        qdd = np.zeros(6) if qdd is None else np.asarray(qdd, float)
        state = self._forward(q, qd, qdd, gravity)
        force, moment = np.zeros(3), np.zeros(3)
        next_origin = state[-1][0]
        torques = np.zeros(6)
        for i in range(5, -1, -1):
            origin, axis, com, inertial_force, inertial_moment = state[i]
            moment = (inertial_moment + moment + np.cross(com, inertial_force)
                      + np.cross(next_origin - origin, force))
            force = inertial_force + force
            torques[i] = axis @ moment
            next_origin = origin
        return torques, force, moment

    def gravity_torques(self, q: Sequence[float]) -> np.ndarray:
        """그 자세로 가만히 버티는 데 필요한 관절 토크 (N·m)."""
        return self.joint_wrenches(q)[0]

    def support_point(self, q: Sequence[float], limits: DynamicsLimits,
                      qd: Optional[Sequence[float]] = None,
                      qdd: Optional[Sequence[float]] = None) -> np.ndarray:
        """바닥 반력 중심 (CoP, base_link x, y). 몸체는 멈춰 있고 팔만 움직인다고 본다."""
        _, force, moment = self.joint_wrenches(q, qd, qdd)
        joint_origin = self.model.link_frames(np.zeros(6))[1][:3, 3]
        base_com = np.asarray(limits.base_com_m, float)
        base_force = np.array([0.0, 0.0, limits.base_mass_kg * GRAVITY_MPS2])
        reaction = base_force + force
        about_origin = np.cross(base_com, base_force) + np.cross(joint_origin, force) + moment
        z = limits.floor_z_m
        return np.array([(z * reaction[0] - about_origin[1]) / reaction[2],
                         (about_origin[0] + z * reaction[1]) / reaction[2]])


def load_dynamics_config(params: dict) -> tuple:
    """
    arm_dynamics.yaml 의 ros__parameters dict → (DynamicsLimits, 손에 든 것 LinkInertia 또는 None).

    payload_mass_kg 가 음수거나 payload_com_m 이 3개가 아니면 ValueError.
    """
    values = dict(params)
    payload_mass = float(values.pop('payload_mass_kg', 0.0))
    payload_com = values.pop('payload_com_m', [0.0, 0.0, 0.0])
    if payload_mass < 0.0 or len(payload_com) != 3:
        raise ValueError('payload_mass_kg 는 0 이상, payload_com_m 은 3개여야 합니다')
    payload = point_mass(payload_mass, payload_com) if payload_mass > 0.0 else None
    return DynamicsLimits.from_dict(values), payload


def support_margin_m(point_xy: Sequence[float], body_half_m: Sequence[float]) -> float:
    """반력 중심에서 발자국 가장 가까운 끝까지 (m, 밖이면 음수)."""
    return float(min(body_half_m[0] - abs(point_xy[0]), body_half_m[1] - abs(point_xy[1])))


def _segment_profile(delta: np.ndarray, limits: DynamicsLimits) -> tuple:
    """한 구간 사다리꼴: 진행률 s(0→1) 의 (최고 속도, 가속, 전체 시간)."""
    vel = np.radians(limits.joint_velocity_limits_dps) * limits.velocity_scale
    acc = np.radians(limits.joint_accel_limits_dps2) * limits.accel_scale
    moving = np.abs(delta) > 1e-9
    if not moving.any():
        return 0.0, 0.0, 0.0
    s_vel = float(np.min(vel[moving] / np.abs(delta[moving])))
    s_acc = float(np.min(acc[moving] / np.abs(delta[moving])))
    if s_vel ** 2 / s_acc >= 1.0:                       # 최고 속도에 닿기 전에 감속 (삼각형)
        s_vel = math.sqrt(s_acc)
        return s_vel, s_acc, 2.0 * s_vel / s_acc
    return s_vel, s_acc, 1.0 / s_vel + s_vel / s_acc


def _progress(t: float, s_vel: float, s_acc: float, total: float) -> tuple:
    """사다리꼴 진행률 (s, ds/dt, d²s/dt²) at t."""
    ramp = s_vel / s_acc
    if t < ramp:
        return 0.5 * s_acc * t * t, s_acc * t, s_acc
    if t > total - ramp:
        left = total - t
        return 1.0 - 0.5 * s_acc * left * left, s_acc * left, -s_acc
    return 0.5 * s_acc * ramp * ramp + s_vel * (t - ramp), s_vel, 0.0


def time_parameterize(path: Sequence[Sequence[float]], limits: DynamicsLimits) -> list:
    """
    경유점 경로 → 시점 목록 [(t_s, q, qd, qdd)]. 경유점마다 멈춘다 (구간마다 사다리꼴).

    경로가 2개 미만이면 ValueError.
    """
    if len(path) < 2:
        raise ValueError('경로에는 경유점이 2개 이상 필요합니다')
    samples, start_t = [], 0.0
    for a, b in zip(path[:-1], path[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        delta = b - a
        s_vel, s_acc, total = _segment_profile(delta, limits)
        if total < MIN_SEGMENT_TIME_S:
            continue
        for t in np.linspace(0.0, total, SAMPLES_PER_SEGMENT):
            s, sd, sdd = _progress(float(t), s_vel, s_acc, total)
            samples.append((start_t + float(t), a + delta * s, delta * sd, delta * sdd))
        start_t += total
    if not samples:
        q = np.asarray(path[0], float)
        samples.append((0.0, q, np.zeros(6), np.zeros(6)))
    return samples


@dataclass
class MotionCheck:
    """경로 동역학 확인 결과."""

    ok: bool
    duration_s: float
    peak_torque_nm: list                # 관절별 최대 |토크|
    peak_torque_ratio: list             # 관절별 최대 |토크| / 한계
    min_support_margin_m: float
    message: str


def check_motion(dynamics: ArmDynamics, path: Sequence[Sequence[float]],
                 limits: Optional[DynamicsLimits] = None) -> MotionCheck:
    """
    관절 경로를 시간 계획대로 움직일 때 토크·반력 중심이 한계 안인지 (마지막 자세에서 멈춰 버티는 것 포함).

    ok 가 False 면 그 경로로 팔을 움직이지 않는다 (message 에 이유).
    """
    limits = limits or DynamicsLimits()
    limits.validate()
    effort = np.asarray(limits.joint_effort_limits_nm, float)
    samples = time_parameterize(path, limits)
    peak = np.zeros(6)
    worst_margin, worst_time = math.inf, 0.0
    for t, q, qd, qdd in samples:
        torques, _, _ = dynamics.joint_wrenches(q, qd, qdd)
        peak = np.maximum(peak, np.abs(torques))
        margin = support_margin_m(dynamics.support_point(q, limits, qd, qdd), limits.body_half_m)
        if margin < worst_margin:
            worst_margin, worst_time = margin, t
    ratio = peak / effort
    duration = samples[-1][0]
    problems = []
    over = [i for i in range(6) if ratio[i] > limits.max_torque_ratio]
    if over:
        problems.append(', '.join(f'joint_{i + 1} 토크 {peak[i]:.0f}/{effort[i]:.0f} N·m'
                                  f' ({ratio[i] * 100:.0f}%)' for i in over))
    if worst_margin < limits.min_support_margin_m:
        problems.append(f'반력 중심 여유 {worst_margin * 100:.1f} cm ({worst_time:.1f} s)')
    message = ('토크·균형 한계 초과: ' + '; '.join(problems)) if problems else (
        f'통과 ({duration:.1f} s, 최대 토크 {ratio.max() * 100:.0f}%)')
    return MotionCheck(not problems, duration, peak.round(2).tolist(), ratio.round(3).tolist(),
                       float(worst_margin), message)
