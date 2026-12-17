"""
밸브 열기·잠그기 경로 (ROS·Isaac 없이 numpy 만): 손잡이 보기 → 잰 값으로 맞추기 → 잡고 돌리기.

각도 0° = 에셋 기본 자세 = 잠김, open_angle_deg(90°) = 열림. 회전축의 + 방향이 여는 쪽이다.
  아래 밸브: 로봇 쪽으로 돌리면 열림, 위 밸브: 위로 올리면 열림. 잠그기는 둘 다 기본 자세로 되돌린다.

탱크 철망을 피하려고 팔 링크(캡슐)·그리퍼(메시에서 잰 상자)와 탱크 모양(상자)의 틈을 본다. 손잡이 자체는 뺀다.
밸브 값은 config/valves.yaml, 손 방향 후보와 탱크 모양은 같은 파일의 operate 항목에서 온다.
"""
from dataclasses import dataclass, field, replace
import math
from typing import Callable, Optional, Sequence

import numpy as np

from solvent.arm import arm_self_collision as links
from solvent.arm.m0609_closed_ik import all_arm_poses
from solvent.arm.m0609_kinematics import ArmModel, axis_angle_matrix
from solvent.arm.valve_close_plan import (
    _line, _solve_chain, arm_collides, PlanOptions, STAGE_APPROACHING, STAGE_RETURNING,
    STAGE_TURNING, ValvePlan,
)

RG2_CAPSULE = 10                   # arm_self_collision.LINK_CAPSULES 의 RG2. 여기서는 아래 상자로 대신한다
# RG2 충돌 메시(assets/robot/rg2/meshes/collision)를 link_6 기준으로 잰 상자 (m). 손가락은 x 방향으로 닫힌다
_HAND_BODY_M = (((-0.043, -0.043, 0.0), (0.043, 0.043, 0.067)), ((-0.049, -0.031, 0.027), (0.049, 0.018, 0.145)))
_FINGERS_OPEN_M = (((-0.074, -0.015, 0.108), (0.074, 0.015, 0.163)), ((-0.074, -0.015, 0.137), (-0.050, 0.015, 0.197)),
                   ((0.050, -0.015, 0.137), (0.074, 0.015, 0.197)))
_FINGERS_CLOSED_M = (((-0.039, -0.015, 0.108), (0.039, 0.015, 0.233)),)
HAND_SAMPLE_M = 0.012              # 그리퍼 상자를 이 간격의 점으로 본다
PATH_CHECK_STEP_RAD = 0.06
TRAVEL_STEP_RAD = 0.35             # 길 찾기에서 가지 하나의 길이
TRAVEL_SPREAD_RAD = 0.8            # 시작·끝 자세에서 이만큼 벗어난 자세까지 길을 찾는다
SHORTEN_TRIES = 60
_ARM = [i for i in range(len(links.LINK_CAPSULES)) if i != RG2_CAPSULE]


# 이 거리(m, 탱크 가운데끼리) 안의 다른 탱크를 팔이 피한다. 탱크 간격은 1.7 m
NEIGHBOR_RANGE_M = 3.0


def _hand_points(boxes: Sequence) -> np.ndarray:
    """그리퍼 상자들을 채운 점 (link_6 기준, N x 3)."""
    grids = [np.meshgrid(*[np.linspace(a, b, math.ceil((b - a) / HAND_SAMPLE_M) + 1) for a, b in zip(low, high)])
             for low, high in boxes]
    return np.concatenate([np.column_stack([axis.ravel() for axis in grid]) for grid in grids])


_HAND_OPEN, _HAND_CLOSED = _hand_points(_HAND_BODY_M + _FINGERS_OPEN_M), _hand_points(_HAND_BODY_M + _FINGERS_CLOSED_M)


@dataclass(frozen=True)
class OperateSpec:
    """밸브 하나 (map 기준, m). 손잡이 값은 모두 잠긴 자세(0°)일 때."""

    valve_id: str
    pivot_m: np.ndarray
    axis: np.ndarray               # + 회전이 여는 쪽
    lever_center_m: np.ndarray
    grip_m: np.ndarray             # 손가락이 무는 점
    grip_back_off_m: float         # 무는 점에서 TCP 를 이만큼 뒤에 둔다
    open_angle_rad: float
    stop: Optional[tuple]          # (x, y, yaw rad)
    front_yaw_rad: float           # 로봇이 탱크를 보는 방향
    lever_size_m: tuple            # (길이, 폭, 회전축 방향 두께)
    hands_deg: tuple               # 잠긴 자세에서 손이 들어가는 (내려다보는 각, 옆 각) 후보
    boxes_m: np.ndarray            # 탱크 모양 N x 2 x 3 (최소, 최대)
    is_top: bool                   # 위 밸브 (폐액을 넣을 때 쓰는 것)
    tank_xyyaw: tuple              # 위 값들이 기준으로 삼은 탱크 자리 (x, y m, yaw rad)
    side_stop_tank: Optional[tuple] = None   # 옆 정지점 (탱크 기준 x, y m, 탱크 대비 yaw rad). 없으면 옆에서 못 다룬다
    side_hands_deg: tuple = ()               # 옆에서 잡을 때의 hands_deg
    neighbor_boxes_m: np.ndarray = field(default_factory=lambda: np.zeros((0, 2, 3)))   # 주변 탱크 모양 (피하기만 한다)


@dataclass
class OperateOptions:
    """경로 조건."""

    plan: PlanOptions
    min_gap_m: float = 0.005              # 팔·그리퍼와 탱크 사이 최소 틈
    travel_tries: int = 400               # 빈손 이동 길 찾기 시도 횟수
    view_travel_tries: int = 40           # 보는 자리는 대신할 곳이 많아 길 찾기를 일찍 포기한다
    view_gap_m: float = 0.05              # 손잡이를 재기 전에는 탱크 자리가 틀릴 수 있어 더 멀리 떨어진다
    view_distances_m: tuple = (0.42, 0.36, 0.50)
    view_elevations_deg: tuple = (30.0, 20.0, 40.0)
    view_sides_deg: tuple = (0.0, 25.0, -25.0)
    view_rolls_deg: tuple = (0.0, 180.0, 90.0, -90.0)
    max_shift_m: float = 0.20             # 잰 자리가 예상과 이보다 다르면 다른 물체로 본다
    angle_margin_deg: float = 25.0        # 잰 각도가 0°~열림에서 이만큼 벗어나도 손잡이로 본다


def load_operate_specs(data: dict) -> dict:
    """valves.yaml 전체 → {valve_id: OperateSpec}. 값이 빠졌거나 잘못되면 ValueError."""
    try:
        specs = {str(name): _spec_from_dict(str(name), item, data['operate'])
                 for name, item in data['valves'].items()}
        return _with_neighbors(specs, np.array(data['operate']['tank_boxes_m'], float).reshape(-1, 2, 3))
    except (KeyError, TypeError) as error:
        raise ValueError(f'valves.yaml 의 밸브 조작 값이 빠졌거나 형식이 틀렸습니다: {error}') from error


def _spec_from_dict(valve_id: str, item: dict, operate: dict) -> OperateSpec:
    kind = operate[item['kind']]
    angle = float(item.get('close_angle_deg', 90.0))
    if not 0.0 < angle <= 180.0:
        raise ValueError(f'[{valve_id}] close_angle_deg 는 0~180: {angle}')
    tank = np.array([float(v) for v in item['tank_xyyaw_deg']])
    turn = axis_angle_matrix((0, 0, 1), math.radians(tank[2]))
    origin = np.array([tank[0], tank[1], 0.0])
    corners = np.array(list(operate['tank_boxes_m']) + list(kind.get('boxes_m', [])), float).reshape(-1, 2, 3)
    corners = corners @ turn.T + origin
    stop = item.get('stop')
    axis = np.array(item['axis'], float)
    return OperateSpec(
        valve_id, np.array(item['pivot_m'], float), axis / np.linalg.norm(axis),
        turn @ np.array(kind['lever_center_m'], float) + origin, turn @ np.array(kind['grip_m'], float) + origin,
        float(kind['grip_back_off_m']), math.radians(angle), None if stop is None else (
            float(stop['x_m']), float(stop['y_m']), math.radians(float(stop['yaw_deg']))),
        math.radians(tank[2] + 90.0), tuple(float(v) for v in kind['lever_size_m']),
        tuple(tuple(float(v) for v in pair) for pair in kind['hands_deg']),
        np.stack([corners.min(axis=1), corners.max(axis=1)], axis=1), item['kind'] == 'top',
        (tank[0], tank[1], math.radians(tank[2])),
        _side_stop(kind.get('side_stop_tank')),
        tuple(tuple(float(v) for v in pair) for pair in kind.get('side_hands_deg', ())))


def _with_neighbors(specs: dict, tank_boxes: np.ndarray) -> dict:
    """
    밸브마다 NEIGHBOR_RANGE_M 안의 다른 탱크 모양을 장애물로 붙인다.

    옆에서 잠그면 로봇이 옆 탱크 앞에 서서, 팔을 거둘 때 옆 탱크를 친다 (2026-12-17 Isaac).
    """
    places = {spec.tank_xyyaw for spec in specs.values()}
    out = {}
    for name, spec in specs.items():
        boxes = []
        for x_m, y_m, yaw in places:
            distance_m = math.hypot(x_m - spec.tank_xyyaw[0], y_m - spec.tank_xyyaw[1])
            if distance_m < 1e-6 or distance_m > NEIGHBOR_RANGE_M:
                continue
            corners = tank_boxes @ axis_angle_matrix((0, 0, 1), yaw).T + np.array([x_m, y_m, 0.0])
            boxes.append(np.stack([corners.min(axis=1), corners.max(axis=1)], axis=1))
        out[name] = replace(spec, neighbor_boxes_m=np.concatenate(boxes) if boxes else np.zeros((0, 2, 3)))
    return out


def obstacles(spec: OperateSpec) -> np.ndarray:
    """팔이 피할 상자 전부 (N x 2 x 3): 그 탱크와 주변 탱크."""
    return np.concatenate([spec.boxes_m, spec.neighbor_boxes_m])


def _side_stop(item) -> Optional[tuple]:
    if item is None:
        return None
    return float(item[0]), float(item[1]), math.radians(float(item[2]))


def side_spec(spec: OperateSpec) -> OperateSpec:
    """
    옆(탱크를 정면에서 볼 때 오른쪽)에서 다루는 밸브 값: 정지점과 손 방향만 바뀐다.

    앞 누출을 밟지 않으려고 쓴다. 옆 값이 없는 밸브(위 밸브)는 ValueError.
    """
    if spec.side_stop_tank is None:
        raise ValueError(f'[{spec.valve_id}] 옆에서 다루는 값이 없습니다 (valves.yaml side_stop_tank)')
    x_m, y_m, yaw = spec.tank_xyyaw
    dx, dy, dyaw = spec.side_stop_tank
    c, s = math.cos(yaw), math.sin(yaw)
    heading = yaw + dyaw
    stop = (x_m + c * dx - s * dy, y_m + s * dx + c * dy, math.atan2(math.sin(heading), math.cos(heading)))
    return replace(spec, stop=stop, hands_deg=spec.side_hands_deg or spec.hands_deg)


@dataclass(frozen=True)
class TankPlaces:
    """탱크가 놓일 수 있는 자리. places: {'N_1', 'A' 등: (x m, y m, yaw rad)}, stations: 주입 작업장 이름."""

    places: dict
    stations: frozenset
    station_boxes_m: np.ndarray    # 작업장에만 있는 장애물 (탱크 기준 N x 2 x 3)


def tank_id_of(valve_id: str) -> str:
    """밸브 이름(IBC_North_1_Top) → 탱크 ID (N_1). task_manager_core.valve_id_for_tank 의 반대."""
    parts = valve_id.split('_')
    if len(parts) != 4 or parts[1] not in ('North', 'South'):
        raise ValueError(f'밸브 이름에서 탱크를 알 수 없습니다: {valve_id}')
    return f'{parts[1][0]}_{parts[2]}'


def load_tank_places(data: dict, specs: dict) -> TankPlaces:
    """valves.yaml 전체와 load_operate_specs 결과 → TankPlaces. 값이 잘못되면 ValueError."""
    try:
        stations = {str(name): (float(x), float(y), math.radians(float(yaw)))
                    for name, (x, y, yaw) in data['operate']['stations_xyyaw_deg'].items()}
        boxes = np.array(data['operate']['station_boxes_m'], float).reshape(-1, 2, 3)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f'valves.yaml 의 주입 작업장 값이 빠졌거나 형식이 틀렸습니다: {error}') from error
    storage = {tank_id_of(name): spec.tank_xyyaw for name, spec in specs.items()}
    return TankPlaces({**storage, **stations}, frozenset(stations), boxes)


def spec_at_place(spec: OperateSpec, place: str, places: TankPlaces) -> OperateSpec:
    """탱크가 place(저장 칸 이름, A, B)에 있을 때의 밸브 값. 모르는 자리(운반 중 등)면 ValueError."""
    if place not in places.places:
        raise ValueError(f'[{spec.valve_id}] 탱크가 밸브를 다룰 수 있는 자리에 없습니다: {place}')
    old, new = spec.tank_xyyaw, places.places[place]
    place_is_home = np.allclose(old, new)      # 다른 자리로 옮기면 주변 탱크를 모른다
    turn = axis_angle_matrix((0, 0, 1), new[2] - old[2])
    old_xyz, new_xyz = np.array([old[0], old[1], 0.0]), np.array([new[0], new[1], 0.0])

    def move(points: np.ndarray) -> np.ndarray:
        return (points - old_xyz) @ turn.T + new_xyz

    corners = move(spec.boxes_m)
    if place in places.stations:
        facing = axis_angle_matrix((0, 0, 1), new[2])
        corners = np.concatenate([corners, places.station_boxes_m @ facing.T + new_xyz])
    stop = spec.stop
    if stop is not None:
        x_m, y_m, _ = move(np.array([stop[0], stop[1], 0.0]))
        yaw = stop[2] + new[2] - old[2]
        stop = (float(x_m), float(y_m), math.atan2(math.sin(yaw), math.cos(yaw)))
    return replace(spec, pivot_m=move(spec.pivot_m), axis=turn @ spec.axis, lever_center_m=move(spec.lever_center_m),
                   grip_m=move(spec.grip_m), stop=stop, front_yaw_rad=spec.front_yaw_rad + new[2] - old[2],
                   boxes_m=np.stack([corners.min(axis=1), corners.max(axis=1)], axis=1), tank_xyyaw=new,
                   neighbor_boxes_m=spec.neighbor_boxes_m if place_is_home else np.zeros((0, 2, 3)))


def lever_center_at(spec: OperateSpec, angle_rad: float) -> np.ndarray:
    """손잡이가 angle_rad 돌아갔을 때 레버 가운데 (map)."""
    return spec.pivot_m + axis_angle_matrix(spec.axis, angle_rad) @ (spec.lever_center_m - spec.pivot_m)


def align_to_measurement(spec: OperateSpec, center_m: np.ndarray, direction: np.ndarray,
                         options: OperateOptions) -> tuple:
    """(실제 자리로 옮긴 spec, 지금 각도 rad). 예상과 너무 다르면 ValueError."""
    closed = spec.lever_center_m - spec.pivot_m
    closed = closed - spec.axis * float(closed @ spec.axis)
    closed /= np.linalg.norm(closed)
    direction = np.asarray(direction, float)
    angle = math.atan2(float(np.cross(closed, direction) @ spec.axis), float(closed @ direction))
    margin = math.radians(options.angle_margin_deg)
    # 긴 방향은 앞뒤를 구분하지 못하므로 둘 중 손잡이가 움직일 수 있는 각도를 고른다
    angles = [a for a in (angle, angle - math.pi, angle + math.pi) if -margin <= a <= spec.open_angle_rad + margin]
    if not angles:
        raise ValueError(f'[{spec.valve_id}] 잰 손잡이 각도({math.degrees(angle):.0f}°)가 움직일 수 있는 범위 밖입니다')
    angle = min(angles, key=lambda a: float(np.linalg.norm(lever_center_at(spec, a) - center_m)))
    shift = np.asarray(center_m, float) - lever_center_at(spec, angle)
    if np.linalg.norm(shift) > options.max_shift_m:
        raise ValueError(f'[{spec.valve_id}] 손잡이가 예상 자리에서 {np.linalg.norm(shift) * 100:.0f} cm 떨어져 있습니다')
    moved = replace(spec, pivot_m=spec.pivot_m + shift, lever_center_m=spec.lever_center_m + shift,
                    grip_m=spec.grip_m + shift, boxes_m=spec.boxes_m + shift)
    return moved, angle


def gap_function(model: ArmModel, base_in_map: np.ndarray, boxes: np.ndarray) -> Callable:
    """(관절값, 손가락 닫힘) → 탱크(map 기준 상자들)까지 최소 틈 (m, 0 이하면 겹침)."""
    low, high = boxes[:, 0], boxes[:, 1]
    along = np.linspace(0.0, 1.0, 7)[None, :, None]
    link_of, starts_m, ends_m = links._FRAMES[_ARM], links._STARTS[_ARM], links._ENDS[_ARM]

    def distance(points: np.ndarray) -> np.ndarray:
        points = points[..., None, :]
        return np.linalg.norm(np.maximum(np.maximum(low - points, points - high), 0.0), axis=-1).min(axis=-1)

    def gap(q, closed: bool = False) -> float:
        every = base_in_map @ np.array(model.link_frames(q))
        frames = every[link_of]
        rotation, origin = frames[:, :3, :3], frames[:, :3, 3]
        starts = np.einsum('nij,nj->ni', rotation, starts_m) + origin
        ends = np.einsum('nij,nj->ni', rotation, ends_m) + origin
        arm = distance(starts[:, None] + (ends - starts)[:, None] * along).min(axis=1) - links._RADII[_ARM]
        flange = every[links.LINK_6]
        hand = distance((_HAND_CLOSED if closed else _HAND_OPEN) @ flange[:3, :3].T + flange[:3, 3])
        return float(min(arm.min(), hand.min()))

    return gap


def _branch(points: list, parents: list) -> list:
    """나무의 마지막 점에서 뿌리까지."""
    index, out = len(points) - 1, []
    while index >= 0:
        out.append(points[index])
        index = parents[index]
    return out


class _Scene:
    """로봇 한 자리에서의 부딪힘 검사 (몸체·바닥·팔끼리 + 탱크)."""

    def __init__(self, model: ArmModel, base_in_map: np.ndarray, boxes: np.ndarray, options: OperateOptions,
                 checkpoint: Optional[Callable[[], None]]):
        self.model, self.options = model, options
        self.to_base = np.linalg.inv(base_in_map)
        self.floor_z = float(-base_in_map[2, 3])
        self.gap = gap_function(model, base_in_map, boxes)
        self.checkpoint = checkpoint or (lambda: None)

    def free(self, q: np.ndarray, closed: bool = False) -> bool:
        """이 관절값에서 탱크·몸체·바닥·팔끼리 모두 떨어져 있는지."""
        return (self.gap(q, closed) >= self.options.min_gap_m
                and not arm_collides(self.model, q, self.floor_z, self.options.plan))

    def edge_free(self, a: np.ndarray, b: np.ndarray, closed: bool = False) -> bool:
        """관절 공간 직선 a → b 가 안전한지 (a 는 이미 확인한 것으로 본다)."""
        count = max(1, math.ceil(float(np.abs(b - a).max()) / PATH_CHECK_STEP_RAD))
        return all(self.free(a + (b - a) * k / count, closed) for k in range(count, 0, -1))

    def clear(self, path: Sequence[np.ndarray], closed: bool = False) -> bool:
        """관절 경유점을 잇는 경로가 모두 안전한지."""
        self.checkpoint()
        return self.free(path[0], closed) and all(self.edge_free(a, b, closed) for a, b in zip(path[:-1], path[1:]))

    def travel(self, start: np.ndarray, goal: np.ndarray) -> Optional[list]:
        """빈손 이동. 곧장 못 가면 양 끝에서 가지를 뻗어 길을 찾는다 (RRT-Connect, 항상 같은 결과)."""
        if self.clear([start, goal]):
            return [start, goal]
        if not (self.free(start) and self.free(goal)):
            return None
        rng = np.random.default_rng(0)
        low, high = np.minimum(start, goal) - TRAVEL_SPREAD_RAD, np.maximum(start, goal) + TRAVEL_SPREAD_RAD
        low, high = np.maximum(low, self.model.lower), np.minimum(high, self.model.upper)
        trees = [([start], [-1]), ([goal], [-1])]
        for count in range(self.options.travel_tries):
            self.checkpoint()
            grown, other = trees[count % 2], trees[1 - count % 2]
            if not self._extend(grown, rng.uniform(low, high)):
                continue
            while self._extend(other, grown[0][-1]):
                if np.abs(other[0][-1] - grown[0][-1]).max() < 1e-9:
                    first, second = (_branch(*tree) for tree in trees)
                    return self._shorten(first[::-1] + second[1:], rng)
        return None

    def _extend(self, tree: tuple, target: np.ndarray) -> bool:
        """가장 가까운 가지에서 target 쪽으로 한 걸음 뻗는다."""
        points, parents = tree
        near = int(np.argmin(np.linalg.norm(np.array(points) - target, axis=1)))
        step = target - points[near]
        size = float(np.abs(step).max())
        if size < 1e-9:
            return False
        new = target.copy() if size <= TRAVEL_STEP_RAD else points[near] + step * TRAVEL_STEP_RAD / size
        if not self.edge_free(points[near], new):
            return False
        points.append(new)
        parents.append(near)
        return True

    def _shorten(self, path: list, rng: np.random.Generator) -> list:
        """돌아가는 구간을 안전한 직선으로 바꾼다."""
        for _ in range(SHORTEN_TRIES):
            if len(path) < 3:
                break
            i, j = sorted(rng.choice(len(path), 2, replace=False))
            if j - i > 1 and self.edge_free(path[i], path[j]):
                path = path[:i + 1] + path[j:]
        return path

    def poses(self, target: np.ndarray, near: np.ndarray) -> list:
        """한 손 자세를 만드는 팔 자세들. near 에서 적게 움직이는 것부터."""
        self.checkpoint()
        return sorted(all_arm_poses(self.model, target), key=lambda q: float(np.abs(q - near).max()))


def _hand_frame(spec: OperateSpec, pitch_deg: float, side_deg: float) -> np.ndarray:
    """잠긴 손잡이를 무는 손 자세 (map). pitch: 내려다보면 음수, side: + 면 로봇이 볼 때 손끝이 오른쪽을 향한다."""
    yaw, pitch = spec.front_yaw_rad - math.radians(side_deg), math.radians(pitch_deg)
    approach = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
    side = np.cross(approach, (0.0, 0.0, 1.0))
    side /= np.linalg.norm(side)
    frame = np.eye(4)                                    # 손가락은 위아래로 닫힌다 (레버가 얇은 쪽)
    frame[:3, :3] = np.column_stack([np.cross(side, approach), np.cross(approach, np.cross(side, approach)), approach])
    frame[:3, 3] = spec.grip_m - approach * spec.grip_back_off_m
    return frame


def _turned(spec: OperateSpec, frame: np.ndarray, angle_rad: float) -> np.ndarray:
    rotation = axis_angle_matrix(spec.axis, angle_rad)
    out = np.eye(4)
    out[:3, :3] = rotation @ frame[:3, :3]
    out[:3, 3] = spec.pivot_m + rotation @ (frame[:3, 3] - spec.pivot_m)
    return out


def _backed(frame: np.ndarray, distance_m: float) -> np.ndarray:
    out = frame.copy()
    out[:3, 3] -= frame[:3, 2] * distance_m
    return out


def plan_operate(model: ArmModel, spec: OperateSpec, base_in_map: np.ndarray, current_q: Sequence[float],
                 home_q: Sequence[float], start_rad: float, goal_rad: float, options: OperateOptions,
                 checkpoint: Optional[Callable[[], None]] = None, *,
                 fold_shift_m: float = 0.0, shift_clear: Optional[Callable] = None) -> ValvePlan:
    """
    손잡이를 start_rad 에서 goal_rad 로 돌리고 home 으로 돌아오는 경로.

    닿지 않거나 무엇에든 부딪히면 ValueError → 팔을 움직이지 않는다. checkpoint: 취소·시간 초과를 확인하는 함수.
    """
    scene = _Scene(model, base_in_map, obstacles(spec), options, checkpoint)
    current, home = np.array(current_q, float), np.array(home_q, float)
    steps = max(1, math.ceil(abs(goal_rad - start_rad) / (math.pi / 2) * options.plan.turn_steps))
    angles = [start_rad + (goal_rad - start_rad) * k / steps for k in range(1, steps + 1)]
    reason = '팔이 손잡이에 닿지 않습니다'
    for index, (pitch_deg, side_deg) in enumerate(spec.hands_deg):
        for flip in (False, True):
            closed = _hand_frame(spec, pitch_deg, side_deg)
            if flip:
                closed[:3, :2] *= -1.0
            grasp = scene.to_base @ _turned(spec, closed, start_rad)
            pre = _backed(grasp, options.plan.pre_grasp_m)
            turn_frames = [scene.to_base @ _turned(spec, closed, a) for a in angles]
            leave = _line(turn_frames[-1], _backed(turn_frames[-1], options.plan.pre_grasp_m),
                          options.plan.linear_step_m)
            for q in scene.poses(grasp, home):
                into = _solve_chain(model, [grasp, *_line(grasp, pre, options.plan.linear_step_m)], q)
                turn = into and _solve_chain(model, [grasp, *turn_frames], q)
                away = turn and _solve_chain(model, [turn_frames[-1], *leave], turn[-1])
                if not away:
                    continue
                if not (scene.clear(into) and scene.clear(turn, closed=True) and scene.clear(away)):
                    reason = '손잡이를 잡고 돌리는 동안 탱크나 몸체에 닿습니다'
                    continue
                go = scene.travel(current, into[-1])
                if go is None:
                    reason = '손잡이 앞까지 탱크에 닿지 않고 갈 수 없습니다'
                    continue
                back = scene.travel(away[-1], home)
                if back is None and fold_shift_m > 0.0:
                    try:
                        moved, shifted_back = plan_shift_then_home(
                            model, spec, base_in_map, away[-1], home, fold_shift_m,
                            options, checkpoint)
                        if shift_clear is not None:
                            shift_clear(base_in_map, moved)
                    except ValueError:
                        pass
                    else:
                        # Final path is valid only after moving the base and replanning.
                        return ValvePlan([(STAGE_APPROACHING, [*go, *into[-2::-1]], 'close'),
                                          (STAGE_TURNING, turn, 'open'),
                                          (STAGE_RETURNING, away, None),
                                          (STAGE_RETURNING, shifted_back, None)],
                                         index, requires_shift=True)
                if back is None:
                    reason = '제자리 또는 차체 이동 후 접기 경로가 없습니다'
                    continue
                return ValvePlan([(STAGE_APPROACHING, [*go, *into[-2::-1]], 'close'), (STAGE_TURNING, turn, 'open'),
                                  (STAGE_RETURNING, away, None), (STAGE_RETURNING, back, None)], index)
    raise ValueError(f'[{spec.valve_id}] 이 위치에서는 {reason} (정지점 확인: valves.yaml stop)')


BASE_SHIFT_STEP_M = 0.02      # 차체를 옮기는 동안 부딪힘을 이 간격으로 확인


def plan_home(model: ArmModel, spec: OperateSpec, base_in_map: np.ndarray, current_q: Sequence[float],
              home_q: Sequence[float], options: OperateOptions,
              checkpoint: Optional[Callable[[], None]] = None) -> list:
    """지금 차체 자리에서 home 으로 접는 관절 경로. 길이 없으면 ValueError."""
    scene = _Scene(model, base_in_map, obstacles(spec), options, checkpoint)
    path = scene.travel(np.array(current_q, float), np.array(home_q, float))
    if path is None:
        raise ValueError(f'[{spec.valve_id}] 이 자리에서 팔을 접는 길이 탱크에 닿습니다')
    return path


def plan_shift_then_home(model: ArmModel, spec: OperateSpec, base_in_map: np.ndarray, current_q: Sequence[float],
                         home_q: Sequence[float], shift_m: float, options: OperateOptions,
                         checkpoint: Optional[Callable[[], None]] = None) -> tuple:
    """
    팔은 그대로 두고 차체를 탱크 정면 반대쪽으로 shift_m [m] 옮긴 뒤 home 으로 접는 계획.

    손잡이 앞에서 바로 접으면 팔꿈치가 탱크 철창에 걸린다 (2026-12-17 Isaac). 탱크 정면과 수직으로만 빼므로
    옆에서 잠글 때도 앞의 누출 쪽으로 가지 않는다. 반환: (옮긴 뒤 base_in_map 4x4, 접는 관절 경로).
    옮기는 동안이나 접는 길에서 부딪히면 ValueError.
    """
    away = -np.array([math.cos(spec.front_yaw_rad), math.sin(spec.front_yaw_rad), 0.0])
    current = np.array(current_q, float)
    count = max(1, math.ceil(shift_m / BASE_SHIFT_STEP_M))
    moved = base_in_map
    for k in range(1, count + 1):
        moved = base_in_map.copy()
        moved[:3, 3] += away * shift_m * k / count
        if not _Scene(model, moved, obstacles(spec), options, checkpoint).free(current):
            raise ValueError(f'[{spec.valve_id}] 팔을 편 채 차체를 빼면 탱크에 닿습니다')
    return moved, plan_home(model, spec, moved, current, home_q, options, checkpoint)


def plan_views(camera_model: ArmModel, spec: OperateSpec, base_in_map: np.ndarray, current_q: Sequence[float],
               options: OperateOptions, checkpoint: Optional[Callable[[], None]] = None):
    """손잡이를 보는 관절 경로를 좋은 순서로 하나씩 내준다. camera_model: TCP 가 카메라 광학 프레임인 팔 모델."""
    careful = replace(options, min_gap_m=options.view_gap_m, travel_tries=options.view_travel_tries)
    scene = _Scene(camera_model, base_in_map, obstacles(spec), careful, checkpoint)
    current = np.array(current_q, float)
    target = (lever_center_at(spec, 0.0) + lever_center_at(spec, spec.open_angle_rad)) / 2
    for side_deg in options.view_sides_deg:
        for elevation_deg in options.view_elevations_deg:
            for distance in options.view_distances_m:
                yaw, pitch = spec.front_yaw_rad + math.radians(side_deg), -math.radians(elevation_deg)
                forward = np.array([math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)])
                right = np.cross(forward, (0.0, 0.0, 1.0))
                right /= np.linalg.norm(right)
                path = _view_path(scene, forward, right, target - forward * distance, current, options)
                if path is not None:
                    yield path
                    break


def _view_path(scene: _Scene, forward, right, position, current, options) -> Optional[list]:
    for roll_deg in options.view_rolls_deg:
        view = np.eye(4)
        view[:3, :3] = axis_angle_matrix(forward, math.radians(roll_deg)) @ np.column_stack(
            [right, np.cross(forward, right), forward])
        view[:3, 3] = position
        for q in scene.poses(scene.to_base @ view, current):
            if not scene.free(q):
                continue
            path = scene.travel(current, q)
            if path is not None:
                return path
    return None
