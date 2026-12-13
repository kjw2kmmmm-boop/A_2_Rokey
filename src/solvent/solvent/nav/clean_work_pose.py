"""
수직 흡입 청소를 위한 마스터 로봇 정지 자세(청소 자리) 계산. ROS 없이 쓰는 순수 함수.

입력은 오염 추정값(SpillEstimate: 중심·반지름, 좌표계 이름)과 주변 고정 물체(Obstacle) 목록이다.
1차 통합에서는 시나리오 값을, 이후에는 손목 CV 결과(spill_from_region)를 같은 형식으로 넣는다.
오염은 높이가 거의 없어 LiDAR·costmap 에 잡히지 않으므로 여기서 직접 피한다.
벽 등 바닥 장애물과 실제 주행 가능 여부는 호출하는 쪽이 Nav2(costmap, ComputePathToPose)로 다시 확인한다.

좌표: 2D, 같은 좌표계(frame_id) 안에서 m, rad. 로봇 자세 yaw 는 차체 앞(+x) 방향.
팔 범위 기준값(reach_forward_m 0.675, 좌우 ±0.10)은 2026-12-14 오프라인 IK 계산 결과
(amr_control.yaml 의 팔 장착·TCP 값, 상판 여유 5.5 cm)이며 Isaac 실행 검증 전이다.
"""
from dataclasses import dataclass, field
import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


@dataclass(frozen=True)
class SpillEstimate:
    """오염 추정값. center_xy (m), radius_m (m, 오염 전체를 덮는 원), source: 'scenario' | 'wrist_cv' 등."""

    center_xy: Point
    radius_m: float
    frame_id: str = 'map'
    source: str = 'scenario'


@dataclass(frozen=True)
class Obstacle:
    """고정 물체 하나 (직사각형). half_size_m = (앞뒤 반, 좌우 반), yaw_rad 는 물체 앞 방향."""

    name: str
    center_xy: Point
    half_size_m: Tuple[float, float]
    yaw_rad: float = 0.0


@dataclass
class WorkPoseOptions:
    """청소 자리 계산 설정 (config/clean_work_pose.yaml)."""

    reach_forward_m: float = 0.675          # 차체 중심(base_link) → 오염 중심, 차체 앞 방향 (m)
    reach_lateral_max_m: float = 0.10       # 팔이 허용하는 좌우 어긋남 (m). 정지 오차 허용 범위로만 쓴다
    body_half_m: Tuple[float, float] = (0.466, 0.395)
    body_spill_gap_m: float = 0.05          # 차체 외곽과 오염 가장자리 최소 간격 (m)
    obstacle_clearance_m: float = 0.15      # 차체 외곽과 고정 물체 최소 간격 (m)
    arm_zone_half_width_m: float = 0.20     # 팔이 내려가는 구역 반폭 (m). 차체 앞면 ~ 오염 중심 너머
    arm_zone_beyond_m: float = 0.10         # 팔 구역이 오염 중심 너머로 더 가는 길이 (m)
    arm_obstacle_clearance_m: float = 0.05  # 팔 구역과 고정 물체 최소 간격 (m)
    heading_samples: int = 72               # 오염 둘레로 시험할 방향 수
    clearance_cap_m: float = 0.60           # 점수에서 이 이상 여유는 같게 본다 (m)
    weight_clearance: float = 1.0           # 여유 1 m 당 점수
    weight_travel: float = 0.2              # 이동 거리 1 m 당 감점
    frame_id: str = 'map'


@dataclass
class WorkPose:
    """청소 자리 후보. x_m, y_m, yaw_rad 는 frame_id 기준 차체 중심 자세."""

    x_m: float
    y_m: float
    yaw_rad: float
    body_spill_gap_m: float
    obstacle_clearance_m: float
    arm_clearance_m: float
    travel_m: float
    score: float
    frame_id: str = 'map'


@dataclass
class WorkPosePlan:
    """계산 결과. poses 는 점수 높은 순. 비어 있으면 reason 에 이유가 있다."""

    poses: List[WorkPose] = field(default_factory=list)
    reason: str = ''


def options_from_params(params: dict) -> WorkPoseOptions:
    """설정 yaml 의 ros__parameters 사전 → WorkPoseOptions. 범위가 틀리면 ValueError."""
    options = WorkPoseOptions()
    for key, value in params.items():
        if not hasattr(options, key):
            continue
        current = getattr(options, key)
        if isinstance(current, tuple):
            value = tuple(float(v) for v in value)
        elif isinstance(current, int) and not isinstance(current, bool):
            value = int(value)
        elif isinstance(current, float):
            value = float(value)
        setattr(options, key, value)
    validate_options(options)
    return options


def validate_options(options: WorkPoseOptions) -> None:
    """설정값 범위 검사. 틀리면 ValueError (노드는 시작하지 않는다)."""
    positive = ('reach_forward_m', 'body_spill_gap_m', 'obstacle_clearance_m',
                'arm_zone_half_width_m', 'clearance_cap_m')
    for name in positive:
        if getattr(options, name) <= 0.0:
            raise ValueError(f'{name} 은 0 보다 커야 합니다: {getattr(options, name)}')
    if len(options.body_half_m) != 2 or min(options.body_half_m) <= 0.0:
        raise ValueError(f'body_half_m 이 잘못됐습니다: {options.body_half_m}')
    if options.reach_forward_m <= options.body_half_m[0]:
        raise ValueError('reach_forward_m 이 차체 앞면보다 짧습니다')
    if options.heading_samples < 4:
        raise ValueError('heading_samples 는 4 이상이어야 합니다')
    for name in ('reach_lateral_max_m', 'arm_zone_beyond_m', 'arm_obstacle_clearance_m',
                 'weight_clearance', 'weight_travel'):
        if getattr(options, name) < 0.0:
            raise ValueError(f'{name} 은 음수일 수 없습니다')


def max_cleanable_radius_m(options: WorkPoseOptions) -> float:
    """이 설정에서 차체가 오염을 밟지 않고 청소할 수 있는 최대 오염 반지름 (m)."""
    return options.reach_forward_m - options.body_half_m[0] - options.body_spill_gap_m


def spill_from_region(points_xy: Sequence[Point], frame_id: str = 'map',
                      source: str = 'wrist_cv') -> SpillEstimate:
    """CV 가 낸 오염 영역 점들(외곽선 또는 픽셀 점, m) → 중심(평균)·반지름(가장 먼 점) 추정."""
    pts = np.asarray(points_xy, float).reshape(-1, 2)
    if len(pts) == 0:
        raise ValueError('오염 영역 점이 없습니다')
    center = pts.mean(axis=0)
    radius = float(np.linalg.norm(pts - center, axis=1).max())
    return SpillEstimate((float(center[0]), float(center[1])), radius, frame_id, source)


def obstacles_from_slots(slots: Iterable[dict], half_size_m: Tuple[float, float],
                         names: Optional[Iterable[str]] = None) -> List[Obstacle]:
    """facility_slots.yaml 의 slots 항목 → IBC 직사각형 목록. names 를 주면 그 칸만."""
    wanted = None if names is None else set(names)
    out = []
    for slot in slots:
        if wanted is not None and slot['name'] not in wanted:
            continue
        out.append(Obstacle(str(slot['name']), (float(slot['x_m']), float(slot['y_m'])),
                            (float(half_size_m[0]), float(half_size_m[1])),
                            math.radians(float(slot.get('yaw_deg', 0.0)))))
    return out


def plan_work_poses(spill: SpillEstimate, obstacles: Sequence[Obstacle], robot_xy: Point,
                    options: Optional[WorkPoseOptions] = None,
                    obstacles_frame_id: Optional[str] = None) -> WorkPosePlan:
    """
    오염을 차체 정면 reach_forward_m 에 두는 정지 자세를 오염 둘레로 만들어 걸러내고 점수순으로 돌려준다.

    거르는 조건: 차체–오염 간격, 차체–고정 물체 간격, 팔 구역–고정 물체 간격.
    점수: 고정 물체 여유(clearance_cap_m 까지) × weight_clearance − 현재 위치에서 직선 거리 × weight_travel.
    """
    options = options or WorkPoseOptions()
    validate_options(options)
    frame = obstacles_frame_id or spill.frame_id
    if spill.frame_id != frame or spill.frame_id != options.frame_id:
        raise ValueError(f'좌표계가 다릅니다: 오염 {spill.frame_id}, 물체 {frame}, 설정 {options.frame_id}')
    if spill.radius_m < 0.0:
        raise ValueError('오염 반지름이 음수입니다')

    limit = max_cleanable_radius_m(options)
    if spill.radius_m > limit:
        return WorkPosePlan([], f'오염 반지름 {spill.radius_m:.3f} m 가 수직 흡입 한계 {limit:.3f} m 보다 큽니다')

    obstacle_polys = [_rect(o.center_xy, o.half_size_m, o.yaw_rad) for o in obstacles]
    center = np.asarray(spill.center_xy, float)
    poses = []
    rejected = {'body_spill': 0, 'body_obstacle': 0, 'arm_obstacle': 0}
    for i in range(options.heading_samples):
        yaw = 2.0 * math.pi * i / options.heading_samples
        forward = np.array([math.cos(yaw), math.sin(yaw)])
        base = center - options.reach_forward_m * forward
        body = _rect(base, options.body_half_m, yaw)

        gap = _polygon_point_distance(body, center) - spill.radius_m
        if gap < options.body_spill_gap_m:
            rejected['body_spill'] += 1
            continue
        body_clear = _min_distance(body, obstacle_polys)
        if body_clear < options.obstacle_clearance_m:
            rejected['body_obstacle'] += 1
            continue
        arm = _arm_zone(base, yaw, options)
        arm_clear = _min_distance(arm, obstacle_polys)
        if arm_clear < options.arm_obstacle_clearance_m:
            rejected['arm_obstacle'] += 1
            continue

        travel = float(np.linalg.norm(base - np.asarray(robot_xy, float)))
        score = (options.weight_clearance * min(body_clear, arm_clear, options.clearance_cap_m)
                 - options.weight_travel * travel)
        poses.append(WorkPose(float(base[0]), float(base[1]), _wrap(yaw), float(gap),
                              float(body_clear), float(arm_clear), travel, float(score), frame))

    poses.sort(key=lambda p: p.score, reverse=True)
    reason = '' if poses else (
        '모든 방향이 막혔습니다 (차체-오염 {body_spill}, 차체-물체 {body_obstacle}, 팔-물체 {arm_obstacle})'
        .format(**rejected))
    return WorkPosePlan(poses, reason)


def _arm_zone(base: np.ndarray, yaw: float, options: WorkPoseOptions) -> np.ndarray:
    """차체 앞면부터 오염 중심 너머까지 팔이 지나는 직사각형."""
    start = options.body_half_m[0]
    end = options.reach_forward_m + options.arm_zone_beyond_m
    forward = np.array([math.cos(yaw), math.sin(yaw)])
    mid = base + forward * (start + end) / 2.0
    return _rect(mid, ((end - start) / 2.0, options.arm_zone_half_width_m), yaw)


def _rect(center: Sequence[float], half: Sequence[float], yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    corners = np.array([[half[0], half[1]], [-half[0], half[1]],
                        [-half[0], -half[1]], [half[0], -half[1]]])
    return corners @ rot.T + np.asarray(center, float)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _segment_point_distance(a: np.ndarray, b: np.ndarray, p: np.ndarray) -> float:
    ab = b - a
    t = float(np.clip(np.dot(p - a, ab) / max(float(np.dot(ab, ab)), 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(a + t * ab - p))


def _inside(poly: np.ndarray, p: np.ndarray) -> bool:
    """볼록 다각형(반시계) 안에 점이 있는지."""
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        if (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < 0.0:
            return False
    return True


def _polygon_point_distance(poly: np.ndarray, p: np.ndarray) -> float:
    if _inside(poly, p):
        return 0.0
    return min(_segment_point_distance(a, b, p) for a, b in zip(poly, np.roll(poly, -1, axis=0)))


def _overlap(p: np.ndarray, q: np.ndarray) -> bool:
    """두 볼록 다각형이 겹치는지 (분리축)."""
    for poly in (p, q):
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            axis = np.array([a[1] - b[1], b[0] - a[0]])
            pa, qa = p @ axis, q @ axis
            if pa.max() < qa.min() or qa.max() < pa.min():
                return False
    return True


def _polygon_distance(p: np.ndarray, q: np.ndarray) -> float:
    if _overlap(p, q):
        return 0.0
    return min(min(_polygon_point_distance(q, v) for v in p),
               min(_polygon_point_distance(p, v) for v in q))


def _min_distance(poly: np.ndarray, others: Sequence[np.ndarray]) -> float:
    return min((_polygon_distance(poly, o) for o in others), default=math.inf)
