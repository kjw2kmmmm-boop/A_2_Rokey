"""
누출 확인 계획 (ROS 없음): CCTV 가 준 누출 중심으로 다가갈 정지점과, 손목 카메라로 바닥을 내려다보는 팔 자세.

흐름
  1. (AMR 담당) 로봇이 누출 근처에 선다. inspect_stop() 은 시험용 정지점 계산 (앞면이 중심에서 standoff_m 앞).
  2. plan_look(): 손목 카메라(광학 프레임: z 앞, x 오른쪽, y 아래)가 누출을 내려다보는 팔 관절값.
     카메라 위치 후보(누출에서 로봇 쪽으로 view_backs_m, 바닥에서 view_heights_m, 광학축 회전 view_rolls_deg)를
     '예상 웅덩이(반경 + 여유)가 영상에 들어오는 비율 → 픽셀당 바닥 크기' 순으로 줄 세워 IK 로 풀고,
     몸체·바닥에 닿지 않는 첫 자세를 쓴다.
     영상 아래쪽은 그리퍼가 가리므로(usable_rows_frac) 누출 중심이 '안 가린 영역의 가운데'에 오게 겨눈다.
  3. (vision/floor_leak_check.py) 카메라 영상 + 깊이로 누출을 다시 찾고 위치·넓이를 잰다
"""
from dataclasses import dataclass, field
import itertools
import math
from typing import Callable, Optional, Sequence

import numpy as np

from solvent.arm.m0609_kinematics import ArmModel, axis_angle_matrix
from solvent.arm.valve_close_plan import (
    arm_collides, COLLISION_CHECK_STEP_RAD, IK_POS_TOL_M, IK_ROT_TOL_RAD, PlanOptions,
)

MIN_APPROACH_DISTANCE_M = 1e-3
MAX_TILT_FROM_DOWN_DEG = 80.0     # 카메라가 거의 수평이면 바닥을 비스듬히 봐서 넓이 오차가 커진다
COVERAGE_RINGS = 6                # 웅덩이 원을 영상에 투영해 볼 때 쓰는 동심원 수
COVERAGE_POINTS_PER_RING = 24
VIEW_RAYS = 8                     # 팔에 가리는지 볼 때 웅덩이 둘레로 긋는 시선 수


@dataclass
class InspectOptions:
    """누출 확인 설정 (config/leak_inspect.yaml 과 같은 이름)."""

    standoff_m: float = 0.5               # 누출 중심 ↔ 로봇 앞면 거리
    body_front_m: float = 0.466           # base_link → 로봇 앞면 (몸체 반 길이)
    view_backs_m: tuple = (0.30, 0.20, 0.40, 0.10, 0.50)   # 카메라 수평 위치: 누출 중심에서 로봇 쪽으로
    view_heights_m: tuple = (0.80, 0.90, 0.70, 1.00, 0.60)  # 카메라 높이 (바닥 기준)
    view_rolls_deg: tuple = (0.0, 180.0, 90.0, -90.0)       # 광학축 둘레 회전 후보 (영상이 돌아갈 뿐)
    plan: PlanOptions = field(default_factory=PlanOptions)   # 몸체·바닥 충돌 기준 (밸브와 같다)
    image_size_px: tuple = (640, 403)     # 손목 카메라 영상 (폭, 높이)
    hfov_deg: float = 90.5                # 수평 화각 (D455 컬러: 2·atan(3.896/2/1.93))
    usable_rows_frac: float = 1.0         # 영상 위에서부터 그리퍼가 가리지 않는 행 비율
    edge_margin_px: float = 8.0           # 웅덩이가 영상 끝에서 이만큼 안쪽에 있어야 '들어옴'
    coverage_margin_m: float = 0.05       # 웅덩이 반경에 더해서 보는 여유 (보는 동안 더 퍼짐)
    min_coverage: float = 0.98            # 이 비율 이상 들어오면 '다 보임'
    min_camera_distance_m: float = 0.6    # 깊이 센서 최소 거리 (D455 약 0.5 m) + 여유
    arm_view_radius_m: float = 0.09       # 위팔·팔뚝 중심선에서 이 거리 안을 지나는 시선은 팔에 가린 것


@dataclass
class LookPlan:
    """팔 자세 결과. path: 지금 → 내려다보는 자세 관절 경유점, camera_in_map: 그때 카메라 광학 프레임 4x4."""

    q: np.ndarray
    path: list
    camera_in_map: np.ndarray
    back_m: float
    height_m: float
    roll_deg: float
    coverage: float = 1.0                 # 웅덩이(반경+여유)가 영상의 보이는 영역에 들어온 비율
    mm_per_px: float = 0.0                # 누출 중심에서 픽셀 하나가 덮는 바닥 크기 (mm)


def inspect_stop(leak_xy: Sequence[float], start_xy: Sequence[float],
                 options: Optional[InspectOptions] = None) -> tuple:
    """
    정지점 (x_m, y_m, yaw_rad): 시작 자리 → 누출 중심 방향을 보고, 앞면이 누출 중심에서 standoff_m 앞.

    시작 자리와 누출 중심이 같으면 방향을 정할 수 없어 ValueError.
    """
    options = options or InspectOptions()
    leak = np.asarray(leak_xy, float)[:2]
    start = np.asarray(start_xy, float)[:2]
    direction = leak - start
    distance = float(np.linalg.norm(direction))
    if distance < MIN_APPROACH_DISTANCE_M:
        raise ValueError('로봇 시작 자리와 누출 중심이 같아 다가갈 방향을 정할 수 없습니다')
    direction /= distance
    stop = leak - direction * (options.standoff_m + options.body_front_m)
    return float(stop[0]), float(stop[1]), math.atan2(direction[1], direction[0])


def look_at(camera_m: Sequence[float], target_m: Sequence[float],
            roll_deg: float = 0.0, pitch_offset_rad: float = 0.0) -> np.ndarray:
    """
    카메라 광학 프레임 4x4 (z = 보는 방향, x = 영상 오른쪽, y = 영상 아래). 위치 camera_m 에서 target_m 을 본다.

    roll_deg: 광학축 둘레 회전. 0 이면 영상 위쪽이 멀리 있는 바닥 (사람이 서서 보는 것과 같다).
    pitch_offset_rad: target 이 영상 가운데가 아니라 세로로 tan(이 각) · fy 픽셀 아래에 오게 (음수면 위).
    """
    eye = np.asarray(camera_m, float)
    z = np.asarray(target_m, float) - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, 1.0])
    if np.linalg.norm(x) < 1e-6:                 # 똑바로 아래를 보면 오른쪽을 아무 방향으로
        x = np.array([0.0, -1.0, 0.0])
    x /= np.linalg.norm(x)
    roll = axis_angle_matrix([0.0, 0.0, 1.0], math.radians(roll_deg))
    pitch = axis_angle_matrix([1.0, 0.0, 0.0], pitch_offset_rad)
    rot = np.column_stack([x, np.cross(z, x), z]) @ roll @ pitch
    pose = np.eye(4)
    pose[:3, :3] = rot
    pose[:3, 3] = eye
    return pose


def camera_matrix(options: InspectOptions) -> np.ndarray:
    """설정의 영상 크기·수평 화각 → 3x3 K (정사각 픽셀, 주점 가운데)."""
    width, height = options.image_size_px
    fx = width / 2.0 / math.tan(math.radians(options.hfov_deg) / 2.0)
    return np.array([[fx, 0.0, width / 2.0], [0.0, fx, height / 2.0], [0.0, 0.0, 1.0]])


def aim_pitch_rad(options: InspectOptions) -> float:
    """누출 중심을 '그리퍼가 가리지 않는 위쪽 영역'의 세로 가운데에 두는 겨눔 각 (음수 = 영상 위쪽)."""
    k = camera_matrix(options)
    target_row = options.usable_rows_frac * options.image_size_px[1] / 2.0
    return math.atan2(target_row - k[1, 2], k[1, 1])


def view_coverage(camera_in_map: np.ndarray, k: np.ndarray, image_size_px: Sequence[int],
                  leak_xy: Sequence[float], radius_m: float, floor_z_m: float = 0.0,
                  usable_rows_frac: float = 1.0, edge_margin_px: float = 0.0) -> float:
    """
    바닥의 원(중심 leak_xy, 반경 radius_m)을 영상에 투영했을 때 '보이는 영역'에 들어오는 비율 (0~1).

    보이는 영역: 영상 끝에서 edge_margin_px 안쪽이고, 위에서부터 usable_rows_frac 행 안 (그리퍼가 가리지 않는 곳).
    """
    rings = [0.0] if radius_m <= 0.0 else np.linspace(0.0, radius_m, COVERAGE_RINGS + 1)
    points = []
    for r in rings:
        count = 1 if r == 0.0 else COVERAGE_POINTS_PER_RING
        for a in np.linspace(0.0, 2.0 * math.pi, count, endpoint=False):
            points.append((leak_xy[0] + r * math.cos(a), leak_xy[1] + r * math.sin(a),
                           floor_z_m, 1.0))
    local = (np.linalg.inv(camera_in_map) @ np.array(points).T)[:3]
    width, height = image_size_px
    in_front = local[2] > 1e-6
    z = np.where(in_front, local[2], 1.0)
    u = k[0, 0] * local[0] / z + k[0, 2]
    v = k[1, 1] * local[1] / z + k[1, 2]
    inside = (in_front & (u >= edge_margin_px) & (u <= width - edge_margin_px)
              & (v >= edge_margin_px) & (v <= usable_rows_frac * height - edge_margin_px))
    return float(inside.mean())


def view_candidates(leak_xy: Sequence[float], base_in_map: np.ndarray, floor_z_m: float,
                    options: InspectOptions) -> list:
    """카메라 자세 후보 [(back, height, roll, 4x4 map)] (설정 순서). 누출 중심을 aim_pitch_rad 로 겨눈다."""
    leak = np.array([leak_xy[0], leak_xy[1], floor_z_m])
    toward_robot = base_in_map[:3, 3] - leak
    toward_robot[2] = 0.0
    norm = float(np.linalg.norm(toward_robot))
    toward_robot = toward_robot / norm if norm > 1e-6 else -base_in_map[:3, 0]
    pitch = aim_pitch_rad(options)
    out = []
    for back, height, roll in itertools.product(options.view_backs_m, options.view_heights_m,
                                                options.view_rolls_deg):
        eye = leak + toward_robot * back + np.array([0.0, 0.0, height])
        tilt = math.degrees(math.atan2(back, height))
        if tilt > MAX_TILT_FROM_DOWN_DEG:
            continue
        out.append((back, height, roll, look_at(eye, leak, roll, pitch)))
    return out


def ranked_views(leak_xy: Sequence[float], base_in_map: np.ndarray, floor_z_m: float,
                 options: InspectOptions, leak_radius_m: float) -> list:
    """
    후보를 '다 보임 → 들어온 비율 큰 → 픽셀당 바닥 크기 작은' 순으로. [(비율, mm/px, back, height, roll, 4x4)].

    카메라가 누출 중심에서 min_camera_distance_m 보다 가까운 후보는 뺀다 (깊이가 안 나온다).
    """
    k = camera_matrix(options)
    radius = max(0.0, leak_radius_m) + options.coverage_margin_m
    leak = np.array([leak_xy[0], leak_xy[1], floor_z_m])
    ranked = []
    for back, height, roll, camera in view_candidates(leak_xy, base_in_map, floor_z_m, options):
        distance = float(np.linalg.norm(camera[:3, 3] - leak))
        if distance < options.min_camera_distance_m:
            continue
        coverage = view_coverage(camera, k, options.image_size_px, leak_xy, radius, floor_z_m,
                                 options.usable_rows_frac, options.edge_margin_px)
        ranked.append((coverage, 1000.0 * distance / k[0, 0], back, height, roll, camera))
    ranked.sort(key=lambda c: (c[0] < options.min_coverage, -round(c[0], 2), c[1]))
    return ranked


def _path_clear(model: ArmModel, a: np.ndarray, b: np.ndarray, floor_z: float,
                options: PlanOptions) -> bool:
    count = max(1, int(math.ceil(np.abs(b - a).max() / COLLISION_CHECK_STEP_RAD)))
    return not any(arm_collides(model, a + (b - a) * i / count, floor_z, options)
                   for i in range(count + 1))


def _segment_distance(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> float:
    """두 선분 사이 최소 거리 (m)."""
    u, v, w = a1 - a0, b1 - b0, a0 - b0
    uu, uv, vv = float(u @ u), float(u @ v), float(v @ v)
    denominator = uu * vv - uv * uv
    s = 0.0 if denominator < 1e-12 else np.clip((uv * (v @ w) - vv * (u @ w)) / denominator, 0, 1)
    t = np.clip((uv * s + v @ w) / max(vv, 1e-12), 0.0, 1.0)
    s = np.clip((uv * t - u @ w) / max(uu, 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(a0 + s * u - b0 - t * v))


def arm_blocks_view(model: ArmModel, q: Sequence[float], target_base: Sequence[float],
                    radius_m: float, arm_radius_m: float) -> bool:
    """
    손목 카메라(model 의 TCP)에서 바닥의 원까지 가는 시선을 위팔·팔뚝이 가리는지.

    손목을 크게 접은 IK 해는 팔뚝이 렌즈 바로 앞에 온다. target_base: 원 중심 (base_link, m).
    """
    frames = [frame[:3, 3] for frame in model.link_frames(q)]
    camera = frames[-1]
    center = np.asarray(target_base, float)
    angles = np.linspace(0.0, 2.0 * math.pi, VIEW_RAYS, endpoint=False)
    points = [center] + [center + radius_m * np.array([math.cos(a), math.sin(a), 0.0])
                         for a in angles]
    links = ((frames[2], frames[3]), (frames[3], frames[4]))      # 위팔, 팔뚝
    return any(_segment_distance(camera, point, start, end) < arm_radius_m
               for point in points for start, end in links)


def _reach(model: ArmModel) -> tuple:
    """(joint_2 원점 base_link m, 거기서 TCP 까지 갈 수 있는 거리의 상한 m). 링크 길이를 모두 더한 값이다."""
    points = [frame[:3, 3] for frame in model.link_frames(np.zeros(6))][2:]
    return points[0], float(sum(np.linalg.norm(b - a) for a, b in zip(points, points[1:])))


def plan_look(model: ArmModel, base_in_map: np.ndarray, leak_xy: Sequence[float],
              current_q: Sequence[float], seeds: Sequence[Sequence[float]],
              options: Optional[InspectOptions] = None, floor_z_m: float = 0.0,
              leak_radius_m: float = 0.0,
              checkpoint: Optional[Callable[[], None]] = None) -> LookPlan:
    """
    손목 카메라가 누출을 내려다보는 관절값과 경로 (지금 자세 → 그 자세, 관절 공간 직선).

    model 의 TCP 는 카메라 광학 프레임이어야 한다 (model.tcp = link_6 → 카메라 광학 4x4).
    leak_radius_m: 예상 웅덩이 반경. 이 원(+coverage_margin_m)이 영상에 다 들어오는 후보 중 가장 자세히 보이는 것부터.
    다 들어오는 자세가 없으면 가장 많이 들어오는 자세 (LookPlan.coverage < min_coverage 로 알 수 있다).
    checkpoint: IK 를 풀기 전마다 부른다. 취소·시간 초과면 여기서 예외를 내서 계산을 끝낸다.
    닿는 자세가 없거나 몸체·바닥에 부딪히면 ValueError → 팔을 움직이지 않는다.
    """
    options = options or InspectOptions()
    to_base = np.linalg.inv(base_in_map)
    floor_point = np.array([base_in_map[0, 3], base_in_map[1, 3], floor_z_m, 1.0])
    floor_base = float((to_base @ floor_point)[2])
    current = np.asarray(current_q, float)
    starts = [current] + [np.asarray(s, float) for s in seeds]
    leak_base = (to_base @ np.array([leak_xy[0], leak_xy[1], floor_z_m, 1.0]))[:3]
    view_radius = max(0.0, leak_radius_m) + options.coverage_margin_m
    shoulder, reach = _reach(model)
    for coverage, mm_per_px, back, height, roll, camera in ranked_views(
            leak_xy, base_in_map, floor_z_m, options, leak_radius_m):
        target = to_base @ camera
        if np.linalg.norm(target[:3, 3] - shoulder) > reach:
            continue                       # 팔을 다 펴도 안 닿음: IK 를 풀어 볼 필요가 없다
        for seed in starts:
            if checkpoint is not None:
                checkpoint()
            q, pos_err, rot_err = model.ik(target, seed)
            if pos_err > IK_POS_TOL_M or rot_err > IK_ROT_TOL_RAD:
                continue
            if arm_collides(model, q, floor_base, options.plan):
                continue
            if arm_blocks_view(model, q, leak_base, view_radius, options.arm_view_radius_m):
                continue
            if not _path_clear(model, current, q, floor_base, options.plan):
                continue
            return LookPlan(q, [current, q], camera, back, height, roll, coverage, mm_per_px)
    raise ValueError(f'누출 ({leak_xy[0]:.2f}, {leak_xy[1]:.2f}) 을 내려다볼 팔 자세가 없습니다 '
                     '(정지점이 너무 멀거나 카메라 후보가 닿지 않음: leak_inspect.yaml 확인)')


def look_target(boxes: Sequence[Sequence[float]]) -> tuple:
    """
    누출 사각형들 [(x_min, y_min, x_max, y_max) m] 을 모두 감싸는 원 ((x, y), 반경 m).

    손목 카메라 판정(wrist_verify)이 사각형 모서리까지 보여야 '없음'이라고 하므로 반경은 대각선의 절반이다.
    비었거나, 유한하지 않거나, 최소값이 최대값보다 작지 않으면 ValueError.
    """
    values = np.asarray([list(box) for box in boxes], float)
    if values.ndim != 2 or values.shape[1:] != (4,) or not np.isfinite(values).all():
        raise ValueError('누출 구역(regions)이 비었거나 숫자가 아닙니다')
    if (values[:, 0] >= values[:, 2]).any() or (values[:, 1] >= values[:, 3]).any():
        raise ValueError('누출 구역(regions)의 최소값은 최대값보다 작아야 합니다')
    low, high = values[:, :2].min(axis=0), values[:, 2:].max(axis=0)
    center = (low + high) / 2.0
    return (float(center[0]), float(center[1])), float(np.linalg.norm(high - low) / 2.0)


def plan_direct(model: ArmModel, base_in_map: np.ndarray, current_q: Sequence[float],
                goal_q: Sequence[float], options: Optional[PlanOptions] = None,
                floor_z_m: float = 0.0) -> list:
    """지금 자세 → goal_q 관절 공간 직선 경로 (rad). 몸체·바닥에 부딪히면 ValueError."""
    floor_point = np.array([base_in_map[0, 3], base_in_map[1, 3], floor_z_m, 1.0])
    floor_base = float((np.linalg.inv(base_in_map) @ floor_point)[2])
    current, goal = np.asarray(current_q, float), np.asarray(goal_q, float)
    if not _path_clear(model, current, goal, floor_base, options or PlanOptions()):
        raise ValueError('[UNREACHABLE] 목표 자세로 가는 길에 팔이 몸체나 바닥, 팔 자신에 닿습니다')
    return [current, goal]
