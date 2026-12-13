"""
누출 앞 정지 거리와 차체-누출 간격 계산 (ROS 없음, 단위 m·rad).

spill_geometry 는 로봇을 원(반경 0.68 m)으로 본다. 멀리서 접근할 때는 그대로 쓰고, 청소 거리(0.80 m)로 다가갈 때만
실제 차체 사각형으로 본다. 원으로 보면 0.80 m 는 어떤 누출에서도 통과할 수 없기 때문이다.
"""
import math
from typing import Sequence

from solvent.common.geometry import angle_difference, rotate_2d
from solvent.nav.spill_geometry import Disk

SWEEP_STEP_M = 0.02                   # 이동 중 간격을 검사하는 거리 간격
SWEEP_STEP_RAD = math.radians(2.0)    # 회전 중 간격을 검사하는 각도 간격
STOP_BUFFER_M = 0.02                  # 접근 정지 거리에 더하는 여유 (검사 기준과 딱 같으면 거절된다)


def disk_from_regions(boxes: Sequence[Sequence[float]]) -> Disk:
    """
    누출 사각형들 [(x_min, y_min, x_max, y_max)] → 감싸는 원.

    CCTV·손목 카메라가 주는 사각형은 웅덩이의 외곽 상자라서, 반경은 긴 변의 절반이다.
    비었거나 값이 잘못되면 ValueError.
    """
    if not boxes or not all(len(b) == 4 and all(map(math.isfinite, b)) for b in boxes):
        raise ValueError('누출 범위가 비었거나 숫자가 아닙니다')
    x_min, y_min = min(b[0] for b in boxes), min(b[1] for b in boxes)
    x_max, y_max = max(b[2] for b in boxes), max(b[3] for b in boxes)
    return Disk((x_min + x_max) / 2.0, (y_min + y_max) / 2.0,
                max(x_max - x_min, y_max - y_min) / 2.0)


def approach_radius(disk_radius_m: float, base_radius_m: float, footprint_radius_m: float,
                    margin_m: float, tolerance_m: float) -> float:
    """접근 정지 거리: 기본 거리(0.95 m)와 누출을 밟지 않는 최소 거리 중 큰 값."""
    return max(base_radius_m,
               disk_radius_m + footprint_radius_m + margin_m + tolerance_m + STOP_BUFFER_M)


def body_gap(pose: Sequence[float], disk: Disk, half_m: Sequence[float]) -> float:
    """차체 사각형(반 길이, 반 폭) 가장자리 ↔ 누출 가장자리 거리 (m). 겹치면 0 이하."""
    forward, left = rotate_2d(disk.x - pose[0], disk.y - pose[1], -pose[2])
    outside = math.hypot(max(abs(forward) - half_m[0], 0.0), max(abs(left) - half_m[1], 0.0))
    return outside - disk.radius


def motion_poses(start: Sequence[float], end: Sequence[float]) -> list:
    """
    시작 자세에서 이동 방향으로 제자리 회전한 뒤 직진하는 동안의 자세들 [(x, y, yaw)].

    앞으로 가든 뒤로 가든 차체 사각형은 같으므로, 적게 도는 쪽을 회전으로 본다.
    """
    x, y, yaw = start
    distance = math.hypot(end[0] - x, end[1] - y)
    if distance < 1e-6:
        return [(x, y, yaw)]
    heading = math.atan2(end[1] - y, end[0] - x)
    turn = angle_difference(heading, yaw)
    if abs(turn) > math.pi / 2.0:
        turn = angle_difference(heading + math.pi, yaw)
    turns = max(1, math.ceil(abs(turn) / SWEEP_STEP_RAD))
    moves = max(1, math.ceil(distance / SWEEP_STEP_M))
    poses = [(x, y, yaw + turn * i / turns) for i in range(turns + 1)]
    poses += [(x + (end[0] - x) * i / moves, y + (end[1] - y) * i / moves, yaw + turn)
              for i in range(1, moves + 1)]
    return poses


def smallest_gap(start: Sequence[float], end: Sequence[float], disks: Sequence[Disk],
                 half_m: Sequence[float]) -> float:
    """이동하는 동안 차체와 누출들 사이의 가장 작은 간격 (m). 누출이 없으면 inf."""
    return min((body_gap(pose, disk, half_m) for pose in motion_poses(start, end)
                for disk in disks), default=math.inf)
