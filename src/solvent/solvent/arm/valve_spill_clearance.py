"""밸브 이동 중 지도 오염 상자와 회전한 차체 사각형의 겹침 검사 (m, rad)."""
import math
from typing import Sequence

from solvent.common.geometry import angle_difference
from solvent.nav.spill_approach_plan import SWEEP_STEP_M, SWEEP_STEP_RAD


def clear_motion(start: Sequence[float], end: Sequence[float],
                 regions: Sequence[Sequence[float]], body_half_m: Sequence[float],
                 margin_m: float) -> bool:
    """두 자세 사이를 보간해 차체와 각 오염 상자가 떨어져 있는지 검사한다."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    rotation = angle_difference(end[2], start[2])
    steps = max(1, math.ceil(math.hypot(dx, dy) / SWEEP_STEP_M),
                math.ceil(abs(rotation) / SWEEP_STEP_RAD))
    for step in range(steps + 1):
        fraction = step / steps
        x, y = start[0] + dx * fraction, start[1] + dy * fraction
        yaw = start[2] + rotation * fraction
        if any(_overlaps(x, y, yaw, box, body_half_m, margin_m) for box in regions):
            return False
    return True


def _overlaps(x: float, y: float, yaw: float, box: Sequence[float],
              body_half_m: Sequence[float], margin_m: float) -> bool:
    """지도와 차체 축에 투영해 두 사각형을 분리할 수 있는지 검사한다."""
    dx, dy = (box[0] + box[2]) * 0.5 - x, (box[1] + box[3]) * 0.5 - y
    box_x = (box[2] - box[0]) * 0.5 + margin_m
    box_y = (box[3] - box[1]) * 0.5 + margin_m
    front, side = body_half_m
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    c, s = abs(cos_yaw), abs(sin_yaw)
    return (abs(dx) <= box_x + front * c + side * s
            and abs(dy) <= box_y + front * s + side * c
            and abs(dx * cos_yaw + dy * sin_yaw) <= front + box_x * c + box_y * s
            and abs(-dx * sin_yaw + dy * cos_yaw) <= side + box_x * s + box_y * c)
