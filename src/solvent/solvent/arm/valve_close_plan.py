"""
밸브 잠그기 경로 계산 (순수 로직, ROS 없이 테스트 가능). amr_control_node 가 부른다.

순서: 지금 자세 → 앞에서 다가가기(pre) → 잡는 점(grasp) → 손잡이 회전축을 따라 close_angle 만큼 돌리기
     → (손가락 벌림) → 돌린 자세에서 뒤로 빼기(retreat) → 기본 자세(home)

밸브 정보(map 기준 회전축·잡는 점·다가가는 방향)는 config/valves.yaml 에서 온다. 지금은 비전(YOLO) 결과 대신
설정값을 쓰고, 나중에 비전이 같은 값(ValveSpec)을 만들어 주면 이 계산은 그대로 쓴다.
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from solvent.arm.arm_self_collision import self_clearance_m
from solvent.arm.m0609_kinematics import ArmModel, axis_angle_matrix

STAGE_APPROACHING = 'APPROACHING'
STAGE_GRASPING = 'GRASPING'
STAGE_TURNING = 'TURNING'
STAGE_RELEASING = 'RELEASING'
STAGE_RETURNING = 'RETURNING'

IK_POS_TOL_M = 2e-3          # 이보다 위치 오차가 크면 닿지 않는 자세로 본다
IK_ROT_TOL_RAD = 1e-2
MAX_JOINT_JUMP_RAD = 1.0     # 이웃 경유점 사이 관절이 이보다 크게 바뀌면 자세가 뒤집힌 것으로 본다
COLLISION_CHECK_STEP_RAD = 0.1


@dataclass
class ValveSpec:
    """
    밸브 하나 (map 기준, m).

    pivot_m: 회전축 위 한 점, axis: 회전축 방향 (오른손 법칙으로 +가 잠그는 쪽),
    grasp_m: 잡는 점 (손잡이 무게중심), approach: 그리퍼가 들어가는 방향 (TCP z),
    jaw: 손가락이 닫히는 방향 (TCP x), close_angle_deg: 잠글 때 돌리는 각도,
    stop: 정지점 (x_m, y_m, yaw_rad) 또는 None (닿는 정지점을 못 찾은 밸브)
    """

    valve_id: str
    pivot_m: np.ndarray
    axis: np.ndarray
    grasp_m: np.ndarray
    approach: np.ndarray
    jaw: np.ndarray
    close_angle_deg: float
    stop: Optional[tuple]
    note: str = ''


@dataclass
class PlanOptions:
    """경로 계산 설정 (amr_control.yaml 에서 온다)."""

    pre_grasp_m: float = 0.10
    turn_steps: int = 9
    linear_step_m: float = 0.02
    body_half_m: tuple = (0.466, 0.395)
    deck_top_m: float = 0.716
    body_margin_m: float = 0.06
    floor_margin_m: float = 0.08
    self_margin_m: float = 0.01       # 팔 링크끼리(그리퍼·카메라 포함) 남겨야 하는 틈
    # 윗면 위로 솟은 물체 (base_link 기준 상자): ((x_min, x_max, y_min, y_max, z_top), ...) m.
    # 차체에 꽂은 청소 도구 손잡이 (윗면 위 약 0.21 m). 빼면 낮게 접다가 걸린다 (2026-12-18 Isaac 74°)
    deck_obstacles_m: tuple = ()


@dataclass
class ValvePlan:
    """관절 경로. stages: [(단계 이름, 관절 경유점 목록, 이 단계 뒤 그리퍼 명령 'open'|'close'|None)]."""

    stages: list
    seed_index: int


def _unit(values: Sequence[float], name: str) -> np.ndarray:
    vec = np.asarray(values, float)
    if vec.shape != (3,) or not np.all(np.isfinite(vec)) or np.linalg.norm(vec) < 1e-9:
        raise ValueError(f'{name} 는 길이 0 이 아닌 3개 숫자여야 합니다: {values}')
    return vec / np.linalg.norm(vec)


def _point(values: Sequence[float], name: str) -> np.ndarray:
    vec = np.asarray(values, float)
    if vec.shape != (3,) or not np.all(np.isfinite(vec)):
        raise ValueError(f'{name} 는 3개 숫자여야 합니다: {values}')
    return vec


def valve_from_dict(valve_id: str, data: dict) -> ValveSpec:
    """밸브 설정(valves.yaml) 한 항목 → ValveSpec. 값이 잘못되면 ValueError (밸브 이름 포함)."""
    try:
        approach = _unit(data['approach'], 'approach')
        jaw = _unit(data['jaw'], 'jaw')
        if abs(float(approach @ jaw)) > 0.1:
            raise ValueError('approach 와 jaw 는 수직이어야 합니다')
        angle = float(data.get('close_angle_deg', 90.0))
        if not 0.0 < angle <= 180.0:
            raise ValueError(f'close_angle_deg 는 0~180 사이여야 합니다: {angle}')
        stop = data.get('stop')
        if stop is not None:
            stop = (float(stop['x_m']), float(stop['y_m']), math.radians(float(stop['yaw_deg'])))
        return ValveSpec(valve_id, _point(data['pivot_m'], 'pivot_m'), _unit(data['axis'], 'axis'),
                         _point(data['grasp_m'], 'grasp_m'), approach, jaw, angle, stop,
                         str(data.get('note', '')))
    except (KeyError, TypeError) as error:
        raise ValueError(f'[{valve_id}] 밸브 설정이 빠졌거나 형식이 틀렸습니다: {error}') from error
    except ValueError as error:
        raise ValueError(f'[{valve_id}] {error}') from error


def load_valves(data: dict) -> dict:
    """밸브 설정(valves.yaml) 전체 (dict) → {valve_id: ValveSpec}."""
    valves = data.get('valves') if isinstance(data, dict) else None
    if not isinstance(valves, dict) or not valves:
        raise ValueError('valves.yaml 에 valves: 항목이 없습니다')
    return {str(name): valve_from_dict(str(name), item) for name, item in valves.items()}


def grasp_frame(spec: ValveSpec) -> np.ndarray:
    """잡는 순간 TCP 자세 (map 기준 4x4): z = approach, x = jaw."""
    z = spec.approach
    x = spec.jaw - z * float(spec.jaw @ z)
    x /= np.linalg.norm(x)
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack([x, np.cross(z, x), z])
    frame[:3, 3] = spec.grasp_m
    return frame


def turned_frame(spec: ValveSpec, frame: np.ndarray, angle_rad: float) -> np.ndarray:
    """손잡이와 함께 회전축(pivot, axis) 둘레로 angle_rad 돌린 TCP 자세."""
    rot = axis_angle_matrix(spec.axis, angle_rad)
    out = np.eye(4)
    out[:3, :3] = rot @ frame[:3, :3]
    out[:3, 3] = spec.pivot_m + rot @ (frame[:3, 3] - spec.pivot_m)
    return out


def _backed_off(frame: np.ndarray, distance_m: float) -> np.ndarray:
    out = frame.copy()
    out[:3, 3] -= frame[:3, 2] * distance_m
    return out


def _line(start: np.ndarray, end: np.ndarray, step_m: float) -> list:
    count = max(1, int(math.ceil(np.linalg.norm(end[:3, 3] - start[:3, 3]) / step_m)))
    points = []
    for i in range(1, count + 1):
        frame = end.copy()
        frame[:3, 3] = start[:3, 3] + (end[:3, 3] - start[:3, 3]) * i / count
        points.append(frame)
    return points


def tcp_waypoints(spec: ValveSpec, options: PlanOptions) -> dict:
    """단계별 TCP 경유점 (map 기준). {'approach': [...], 'turn': [...], 'retreat': [...]}."""
    grasp = grasp_frame(spec)
    pre = _backed_off(grasp, options.pre_grasp_m)
    angle = math.radians(spec.close_angle_deg)
    steps = options.turn_steps
    turn = [turned_frame(spec, grasp, angle * i / steps) for i in range(1, steps + 1)]
    return {
        'approach': [pre] + _line(pre, grasp, options.linear_step_m),
        'turn': turn,
        'retreat': _line(turn[-1], _backed_off(turn[-1], options.pre_grasp_m),
                         options.linear_step_m),
    }


def arm_collides(model: ArmModel, q: Sequence[float], floor_z_m: float,
                 options: PlanOptions) -> bool:
    """
    팔이 로봇 몸체(윗면 아래 상자)·윗면 위 물체(deck_obstacles_m)나 바닥, 또는 팔 자신에 닿는지 (base_link 기준).

    몸체·바닥은 팔 중심선으로 보고 링크 반경은 body_margin_m, 팔끼리는 캡슐 모양으로 보고 틈은 self_margin_m.
    """
    hx, hy = options.body_half_m
    margin = options.body_margin_m
    for point in model.centerline_points(q)[8:]:      # 받침 → joint_1 구간은 몸체 위에 고정이라 뺀다
        over_deck = abs(point[0]) < hx + margin and abs(point[1]) < hy + margin
        if over_deck and point[2] < options.deck_top_m + margin:
            return True
        for x_min, x_max, y_min, y_max, z_top in options.deck_obstacles_m:
            if (x_min - margin < point[0] < x_max + margin and y_min - margin < point[1] < y_max + margin
                    and point[2] < z_top + margin):
                return True
        if point[2] < floor_z_m + options.floor_margin_m:
            return True
    return self_clearance_m(model, q) < options.self_margin_m


def _solve_chain(model: ArmModel, targets: list, seed: np.ndarray) -> Optional[list]:
    q = seed
    out = []
    for target in targets:
        q, pos_err, rot_err = model.ik(target, q)
        if pos_err > IK_POS_TOL_M or rot_err > IK_ROT_TOL_RAD:
            return None
        if out and np.abs(q - out[-1]).max() > MAX_JOINT_JUMP_RAD:
            return None
        out.append(q.copy())
    return out


def _path_clear(model: ArmModel, path: list, floor_z_m: float, options: PlanOptions) -> bool:
    for a, b in zip(path[:-1], path[1:]):
        count = max(1, int(math.ceil(np.abs(b - a).max() / COLLISION_CHECK_STEP_RAD)))
        for i in range(count + 1):
            if arm_collides(model, a + (b - a) * i / count, floor_z_m, options):
                return False
    return True


def plan_valve_close(model: ArmModel, spec: ValveSpec, base_in_map: np.ndarray,
                     current_q: Sequence[float], home_q: Sequence[float],
                     seeds: Sequence[Sequence[float]],
                     options: Optional[PlanOptions] = None) -> ValvePlan:
    """
    지금 로봇 자세(base_in_map: map → base_link 4x4)에서 밸브를 잠그는 관절 경로를 만든다.

    seeds: IK 시작 자세 후보 (지금 자세 다음으로 차례로 시도). 닿지 않거나 몸체·바닥에 닿으면 ValueError
    (이유 포함) → 팔을 움직이지 않는다.
    """
    options = options or PlanOptions()
    to_base = np.linalg.inv(base_in_map)
    # map z=0 바닥이 base_link 에서 얼마 높이인지 (로봇 바로 아래 점)
    floor_z = float((to_base @ np.array([base_in_map[0, 3], base_in_map[1, 3], 0.0, 1.0]))[2])
    waypoints = {key: [to_base @ frame for frame in frames]
                 for key, frames in tcp_waypoints(spec, options).items()}
    current = np.array(current_q, float)
    home = np.array(home_q, float)
    candidates = [current] + [np.array(s, float) for s in seeds]
    for index, seed in enumerate(candidates):
        approach = _solve_chain(model, waypoints['approach'], seed)
        if approach is None:
            continue
        turn = _solve_chain(model, waypoints['turn'], approach[-1])
        if turn is None:
            continue
        retreat = _solve_chain(model, waypoints['retreat'], turn[-1])
        if retreat is None:
            continue
        stages = [
            (STAGE_APPROACHING, [current] + approach, 'close'),
            (STAGE_TURNING, [approach[-1]] + turn, 'open'),
            (STAGE_RETURNING, [turn[-1]] + retreat + [home], None),
        ]
        if all(_path_clear(model, path, floor_z, options) for _, path, _ in stages):
            return ValvePlan(stages, index)
    raise ValueError(f'[{spec.valve_id}] 이 위치에서는 팔이 밸브에 닿지 않거나 몸체·바닥·팔끼리 부딪힙니다 '
                     f'(정지점 확인: valves.yaml stop)')


class StagePath:
    """
    한 단계의 관절 경유점을 이어서 한 번에 움직이는 시간표 (경유점마다 멈추지 않고, 단계 처음과 끝만 속도 0).

    경유점 사이는 관절 공간 직선, 진행률은 smoothstep. 가장 많이 움직이는 관절의 최고 속도가 max_joint_speed 이하.
    """

    def __init__(self, path: Sequence[Sequence[float]], max_joint_speed_rad_s: float,
                 min_duration_sec: float = 0.2):
        """경유점(2개 이상)과 관절 최고 속도 (rad/s)."""
        if max_joint_speed_rad_s <= 0.0:
            raise ValueError(f'max_joint_speed_rad_s 는 0 보다 커야 합니다: {max_joint_speed_rad_s}')
        self.points = [np.asarray(q, float) for q in path]
        if len(self.points) < 2:
            raise ValueError('경유점이 2개 이상 필요합니다')
        steps = [float(np.abs(b - a).max()) for a, b in zip(self.points[:-1], self.points[1:])]
        self.cumulative = np.concatenate([[0.0], np.cumsum(steps)])
        # smoothstep 최고 속도는 평균의 1.5 배 → 평균 속도를 그만큼 낮춘다
        average_time = float(self.cumulative[-1]) / max_joint_speed_rad_s
        self.duration_sec = max(min_duration_sec, 1.5 * average_time)

    def sample(self, elapsed_sec: float) -> np.ndarray:
        """시작 후 elapsed_sec 에서 관절 목표 (rad)."""
        s = min(max(elapsed_sec / self.duration_sec, 0.0), 1.0)
        s = s * s * (3.0 - 2.0 * s)
        total = float(self.cumulative[-1])
        if total <= 0.0:
            return self.points[-1].copy()
        distance = s * total
        index = int(np.searchsorted(self.cumulative, distance, side='right')) - 1
        index = min(max(index, 0), len(self.points) - 2)
        span = self.cumulative[index + 1] - self.cumulative[index]
        local = 0.0 if span <= 0.0 else (distance - self.cumulative[index]) / span
        return self.points[index] + (self.points[index + 1] - self.points[index]) * local

    @property
    def end(self) -> np.ndarray:
        """마지막 경유점."""
        return self.points[-1].copy()
