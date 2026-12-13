"""
수직 흡입 팔 경로 계산 (ROS 없음). 그리퍼 끝(TCP)을 오염 중심 위에서 바닥 쪽으로 수직으로 내렸다가 올린다.

순서: 현재 자세 → (관절 보간) 대기 자세 → (직선) 바닥 근처 → (직선) 대기 자세 → (관절 보간) 접는 자세.
모든 구간을 valve_close_plan 의 몸체·바닥 검사(arm_collides)로 확인한다.
흡입 구간만 상판 여유를 body_margin_m(기본 0.055)로 둔다: 6 cm 그대로면 팔이 내려가는 자세가 하나도 없다
(2026-12-14 오프라인 계산, 최소 침범 0.4 cm). 이 값은 안전 기준이라 바꿀 때 팀에 알린다.

좌표: base_link 기준 m, rad. 바닥 높이 floor_z_m 도 base_link 기준.
한계: 팔 자기충돌, 카메라 하우징, 시설 배관은 검사하지 않는다 (clean_work_pose 의 팔 구역 검사로 배관을 피한다).
"""
from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .m0609_kinematics import ArmModel
from .valve_close_plan import _line, _path_clear, _solve_chain, arm_collides, PlanOptions

# 2026-12-14 오프라인 탐색에서 수직 흡입이 풀린 자세 (팀 ik_seeds 로는 안 풀린다). IK 시작값으로만 쓴다
SUCTION_SEEDS_RAD = (
    (-0.02, 1.96, 1.26, -3.15, 0.08, -3.15),
    (-0.01, 1.96, 1.13, -0.02, 0.05, -1.57),
    (-0.02, 1.98, 1.37, -3.14, -6.07, 1.55),
    (-0.02, 2.02, 1.46, 3.14, 0.34, 1.55),
)


@dataclass
class SuctionOptions:
    """수직 흡입 설정 (config/suction_arm.yaml)."""

    hover_m: float = 0.12               # 오염 위 대기 높이 (바닥 기준, m)
    tip_clearance_m: float = 0.04       # 흡입할 때 그리퍼 끝과 바닥 간격 (m). 바닥 높이가 -0.026 이어도 풀리는 값
    line_step_m: float = 0.02           # 직선 구간 경유점 간격 (m)
    body_half_m: Tuple[float, float] = (0.466, 0.395)
    deck_top_m: float = 0.716
    body_margin_m: float = 0.055        # 흡입 구간 상판 여유 (팀 기본 0.06 보다 5 mm 작다)
    floor_margin_m: float = 0.005       # 팔 중심선과 바닥 최소 간격 (끝점이 바닥 가까이 가야 해서 작다)
    wrist_yaw_offsets_deg: Tuple[float, ...] = (0.0, 90.0, -90.0, 180.0)


@dataclass
class SuctionPlan:
    """계산 결과. success 가 False 면 경로는 비어 있고 reason 에 이유가 있다."""

    success: bool
    reason: str = ''
    to_hover: List[np.ndarray] = field(default_factory=list)   # 현재 → 대기 (관절 보간 끝점)
    descend: List[np.ndarray] = field(default_factory=list)    # 대기 → 바닥 근처 (경유점마다)
    ascend: List[np.ndarray] = field(default_factory=list)     # 바닥 근처 → 대기
    to_home: List[np.ndarray] = field(default_factory=list)    # 대기 → 접는 자세
    wrist_yaw_deg: float = 0.0


def down_frame(x_m: float, y_m: float, z_m: float, yaw_rad: float) -> np.ndarray:
    """TCP +z 가 아래(-z)를 보는 4x4. yaw_rad 는 TCP x 축 방향."""
    z_axis = np.array([0.0, 0.0, -1.0])
    x_axis = np.array([math.cos(yaw_rad), math.sin(yaw_rad), 0.0])
    frame = np.eye(4)
    frame[:3, :3] = np.column_stack([x_axis, np.cross(z_axis, x_axis), z_axis])
    frame[:3, 3] = [x_m, y_m, z_m]
    return frame


def spill_in_base(spill_xy_map: Sequence[float], base_in_map: np.ndarray) -> Tuple[float, float]:
    """오염 중심 map 좌표 → base_link 기준 (x, y)."""
    point = np.linalg.inv(base_in_map) @ np.array([spill_xy_map[0], spill_xy_map[1], 0.0, 1.0])
    return float(point[0]), float(point[1])


def plan_suction(model: ArmModel, spill_xy: Sequence[float], floor_z_m: float,
                 current_q: Sequence[float], home_q: Sequence[float],
                 seeds: Sequence[Sequence[float]] = (),
                 options: Optional[SuctionOptions] = None) -> SuctionPlan:
    """
    base_link 기준 오염 중심 spill_xy 로 수직 흡입 경로를 찾는다.

    seeds: 팀 ik_seeds_rad 등 추가 IK 시작값. SUCTION_SEEDS_RAD 는 항상 함께 시도한다.
    반환: 첫 번째로 모든 구간이 충돌 검사를 통과한 경로.
    """
    options = options or SuctionOptions()
    check = PlanOptions(linear_step_m=options.line_step_m, body_half_m=tuple(options.body_half_m),
                        deck_top_m=options.deck_top_m, body_margin_m=options.body_margin_m,
                        floor_margin_m=options.floor_margin_m)
    current = np.asarray(current_q, float)
    home = np.asarray(home_q, float)
    candidates = [current, home] + [np.asarray(s, float) for s in seeds] + \
        [np.asarray(s, float) for s in SUCTION_SEEDS_RAD]
    x_m, y_m = float(spill_xy[0]), float(spill_xy[1])
    toward = math.atan2(y_m, x_m)
    counts = {'ik': 0, 'collision': 0}

    for offset in options.wrist_yaw_offsets_deg:
        yaw = toward + math.radians(offset)
        hover = down_frame(x_m, y_m, floor_z_m + options.hover_m, yaw)
        touch = down_frame(x_m, y_m, floor_z_m + options.tip_clearance_m, yaw)
        down_targets = [hover] + _line(hover, touch, options.line_step_m)
        up_targets = _line(touch, hover, options.line_step_m)
        for seed in candidates:
            descend = _solve_chain(model, down_targets, seed)
            ascend = descend and _solve_chain(model, up_targets, descend[-1])
            if not descend or not ascend:
                counts['ik'] += 1
                continue
            path = [current] + descend + ascend + [home]
            if (arm_collides(model, current, floor_z_m, check)
                    or not _path_clear(model, path, floor_z_m, check)):
                counts['collision'] += 1
                continue
            return SuctionPlan(True, '', [current, descend[0]], descend, ascend,
                               [ascend[-1], home], offset)
    return SuctionPlan(False, f'수직 흡입 경로 없음: 오염 ({x_m:.3f}, {y_m:.3f}) m, '
                              f'IK 실패 {counts["ik"]}, 충돌 {counts["collision"]}')


def tcp_height_m(model: ArmModel, q: Sequence[float]) -> float:
    """TCP 높이 (base_link 기준 m). 시험·로그용."""
    return float(model.fk(q)[2, 3])
