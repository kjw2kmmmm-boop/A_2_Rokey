"""
바닥 닦기 경로 계산 (ROS 없음). 단위 m·rad, 결과는 관절 경유점.

isaac_sim/scripts/clean_floor_plan.py (데모)의 지그재그 방식을 노드용으로 옮긴 것이다. 그 파일은 Isaac 쪽 모듈이라
solvent 패키지에서 불러올 수 없다. 청소 도구를 이미 잡고 있다고 보고, 꺼내기·넣기는 하지 않는다.

도구는 세운 채로 든다: TCP z = 아래, TCP y = 헤드 폭 방향(로봇 앞뒤). 옆(y)으로 훑고 앞뒤(x)로 줄을 옮긴다.
"""
from dataclasses import dataclass, field
import math
from typing import Callable, Optional, Sequence

import numpy as np

from solvent.arm.leak_inspect_plan import plan_direct
from solvent.arm.m0609_kinematics import ArmModel
from solvent.arm.valve_close_plan import (
    arm_collides, COLLISION_CHECK_STEP_RAD, IK_POS_TOL_M, IK_ROT_TOL_RAD, PlanOptions,
)

# TCP 자세 (base_link 기준): x = 조 방향(+y 의 반대), y = 헤드 폭(앞), z = 아래
TOOL_DOWN = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


@dataclass(frozen=True)
class CleanOptions:
    """청소 도구·경로 설정 (config/clean_area.yaml 과 같은 이름). 기본값은 데모 흡입기 치수다."""

    tool_length_m: float = 0.40          # 잡는 점 → 헤드 밑면
    head_length_m: float = 0.24          # 헤드 폭 (로봇 앞뒤 방향)
    head_width_m: float = 0.07           # 헤드 두께 (옆으로 훑는 방향)
    nozzle_gap_m: float = 0.01           # 청소 중 헤드 밑면 ↔ 바닥
    sweep_step_m: float = 0.12           # 줄 간격 (헤드 폭의 절반 → 겹쳐 지나간다)
    area_margin_m: float = 0.03          # 누출 범위에서 더 닦는 여유
    hover_m: float = 0.10                # 시작·끝에서 헤드를 띄우는 높이
    body_gap_m: float = 0.02             # 헤드 뒤끝과 차체 앞면 사이 최소 간격
    clean_speed_mps: float = 0.10        # 닦을 때 헤드 평균 속도
    waypoint_step_m: float = 0.04        # 경유점 간격 (촘촘할수록 헤드가 똑바로 움직인다)
    plan: PlanOptions = field(default_factory=PlanOptions)

    def __post_init__(self) -> None:
        """값이 잘못되면 ValueError."""
        for name in ('tool_length_m', 'head_length_m', 'head_width_m', 'sweep_step_m', 'hover_m',
                     'clean_speed_mps', 'waypoint_step_m'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} 는 0 보다 커야 합니다: {value}')
        if min(self.nozzle_gap_m, self.area_margin_m, self.body_gap_m) < 0.0:
            raise ValueError('nozzle_gap_m, area_margin_m, body_gap_m 는 0 이상이어야 합니다')
        if self.sweep_step_m > self.head_length_m:
            raise ValueError('sweep_step_m 가 head_length_m 보다 크면 안 닦이는 줄이 생깁니다')


@dataclass
class CleanPlan:
    """닦기 경로. approach: 지금 자세 → 바닥, sweep: 닦는 구간, lift: 바닥에서 띄우기."""

    approach: list
    sweep: list
    lift: list
    sweep_length_m: float


def area_in_base(boxes: Sequence[Sequence[float]], base_in_map: np.ndarray,
                 margin_m: float) -> tuple:
    """Map 의 누출 사각형들 → base_link 기준 (x_min, x_max, y_min, y_max) + 여유. 잘못되면 ValueError."""
    values = np.asarray([list(box) for box in boxes], float)
    if values.ndim != 2 or values.shape[1:] != (4,) or not np.isfinite(values).all():
        raise ValueError('[BAD_REQUEST] 누출 구역(regions)이 비었거나 숫자가 아닙니다')
    center = (values[:, :2].min(axis=0) + values[:, 2:].max(axis=0)) / 2.0
    half = (values[:, 2:].max(axis=0) - values[:, :2].min(axis=0)) / 2.0
    if (half <= 0.0).any():
        raise ValueError('[BAD_REQUEST] 누출 구역의 최소값은 최대값보다 작아야 합니다')
    point = np.linalg.inv(base_in_map) @ np.array([center[0], center[1], 0.0, 1.0])
    # 웅덩이는 둥글어서 로봇이 비스듬히 서도 크기가 커지지 않는다 → 긴 변을 지름으로 본다
    radius = float(half.max()) + margin_m
    return point[0] - radius, point[0] + radius, point[1] - radius, point[1] + radius


def sweep_lanes(x_min: float, x_max: float, options: CleanOptions) -> list:
    """헤드 가운데가 지나갈 앞뒤 위치들 (m). 헤드 폭이 범위를 빈틈없이 덮는다."""
    first, last = x_min + options.head_length_m / 2.0, x_max - options.head_length_m / 2.0
    if last <= first:
        return [(x_min + x_max) / 2.0]
    count = math.ceil((last - first) / options.sweep_step_m - 1e-9)
    return [first + (last - first) * i / count for i in range(count + 1)]


def sweep_corners(area: Sequence[float], options: CleanOptions) -> list:
    """지그재그 꺾이는 점 [(x, y)] (헤드 가운데, base_link). 몸체에 닿으면 ValueError."""
    x_min, x_max, y_min, y_max = area
    lanes = sweep_lanes(x_min, x_max, options)
    nearest = lanes[0] - options.head_length_m / 2.0
    limit = options.plan.body_half_m[0] + options.body_gap_m
    if nearest < limit:
        raise ValueError(f'[UNREACHABLE] 누출이 로봇에 너무 가까움: 헤드 뒤끝 {nearest:.3f} m < '
                         f'차체 앞 {limit:.3f} m')
    half = options.head_width_m / 2.0
    start, end = y_min + half, max(y_max - half, y_min + half)
    corners = []
    for index, x in enumerate(lanes):
        row = [(x, start), (x, end)]
        corners += row if index % 2 == 0 else row[::-1]
    return corners


def _points_between(corners: Sequence[Sequence[float]], step_m: float) -> list:
    points = [np.asarray(corners[0], float)]
    for a, b in zip(corners[:-1], corners[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        count = max(1, math.ceil(float(np.linalg.norm(b - a)) / step_m))
        points += [a + (b - a) * i / count for i in range(1, count + 1)]
    return points


def _clear(model: ArmModel, path: Sequence[np.ndarray], floor_z_m: float,
           options: PlanOptions) -> bool:
    for a, b in zip(path[:-1], path[1:]):
        count = max(1, int(math.ceil(np.abs(b - a).max() / COLLISION_CHECK_STEP_RAD)))
        if any(arm_collides(model, a + (b - a) * i / count, floor_z_m, options)
               for i in range(count + 1)):
            return False
    return True


def _target(xy: Sequence[float], z_m: float) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = TOOL_DOWN
    pose[:3, 3] = (xy[0], xy[1], z_m)
    return pose


def _solve(model: ArmModel, targets: Sequence[np.ndarray], seed: np.ndarray,
           checkpoint: Callable[[], None]) -> Optional[list]:
    """경유점을 이어서 푼다. 앞 해에서 시작하므로 자세가 튀지 않는다. 안 닿으면 None."""
    path, q = [], seed
    for target in targets:
        checkpoint()
        q, position_error, rotation_error = model.ik(target, q)
        if position_error > IK_POS_TOL_M or rotation_error > IK_ROT_TOL_RAD:
            return None
        path.append(q)
    return path


def plan_clean_via_home(model: ArmModel, base_in_map: np.ndarray,
                        boxes: Sequence[Sequence[float]], current_q: Sequence[float],
                        home_q: Sequence[float], seeds: Sequence[Sequence[float]],
                        options: CleanOptions, floor_z_m: float = 0.0,
                        checkpoint: Callable[[], None] = lambda: None) -> CleanPlan:
    """
    plan_clean 과 같지만, 지금 자세에서 바로 못 가면 접은 자세(home_q)를 거쳐 간다.

    확인 자세에 따라 손목이 돌아가 있어, 바로 내리면 팔이 몸체에 닿는 경우가 있다 (큰 누출에서 확인).
    """
    try:
        return plan_clean(model, base_in_map, boxes, current_q, seeds, options, floor_z_m,
                          checkpoint)
    except ValueError as direct_error:
        try:
            fold = plan_direct(model, base_in_map, current_q, home_q, options.plan, floor_z_m)
        except ValueError:
            raise direct_error
    plan = plan_clean(model, base_in_map, boxes, home_q, seeds, options, floor_z_m, checkpoint)
    return CleanPlan([*fold[:-1], *plan.approach], plan.sweep, plan.lift, plan.sweep_length_m)


def plan_clean(model: ArmModel, base_in_map: np.ndarray, boxes: Sequence[Sequence[float]],
               current_q: Sequence[float], seeds: Sequence[Sequence[float]],
               options: Optional[CleanOptions] = None, floor_z_m: float = 0.0,
               checkpoint: Callable[[], None] = lambda: None) -> CleanPlan:
    """
    지금 자세에서 누출 범위를 닦는 관절 경로.

    model: TCP 가 잡는 점인 팔 모델, base_in_map: map → base_link 4x4, boxes: 누출 범위 (map, m),
    floor_z_m: map 에서 바닥 높이, checkpoint: 취소·시간 초과를 확인하는 함수 (예외를 내면 중단).
    닿지 않거나 몸체·바닥에 부딪히면 ValueError → 팔을 움직이지 않는다.
    """
    options = options or CleanOptions()
    corners = sweep_corners(area_in_base(boxes, base_in_map, options.area_margin_m), options)
    floor_point = np.array([base_in_map[0, 3], base_in_map[1, 3], floor_z_m, 1.0])
    floor_base = float((np.linalg.inv(base_in_map) @ floor_point)[2])
    low = floor_base + options.nozzle_gap_m + options.tool_length_m
    high = low + options.hover_m
    points = _points_between(corners, options.waypoint_step_m)
    targets = ([_target(points[0], high)] + [_target(point, low) for point in points]
               + [_target(points[-1], high)])
    current = np.asarray(current_q, float)
    for seed in [current] + [np.asarray(s, float) for s in seeds]:
        path = _solve(model, targets, seed, checkpoint)
        if path is None or not _clear(model, [current] + path, floor_base, options.plan):
            continue
        length = sum(float(np.linalg.norm(b - a)) for a, b in zip(points[:-1], points[1:]))
        return CleanPlan([current] + path[:2], path[1:-1], path[-2:], length)
    raise ValueError('[UNREACHABLE] 누출 범위를 다 닦을 팔 자세가 없습니다 '
                     '(로봇 거리·방향 또는 누출 크기 확인)')
