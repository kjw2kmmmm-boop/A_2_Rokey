"""
밸브 정지점 정밀 주차: Nav2 가 세운 뒤 남은 오차를 천천히 없앤다 (ROS 없음).

Nav2 는 목표에서 25 cm·14° 안이면 도착으로 본다. 오른쪽 옆 정지점은 주차 오차 몇 cm·몇 도에도 팔이 손잡이를
놓치거나 탱크에 닿아서 (2026-12-17 Isaac), 1 cm·1° 안으로 맞춘다. Ridgeback 은 옆으로도 움직인다.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ParkOptions:
    """정밀 주차 기준."""

    tolerance_m: float = 0.01            # 이 안이면 도착
    yaw_tolerance_rad: float = math.radians(1.0)
    max_speed_mps: float = 0.05
    max_yaw_rate_radps: float = 0.15
    gain_per_sec: float = 1.0            # 오차(m, rad) × 이 값 = 속도. 가까울수록 느려진다
    min_speed_mps: float = 0.01          # 이보다 느리면 바닥 마찰에 멈춰 버린다
    max_error_m: float = 0.30            # 이보다 멀면 정밀 주차로 맞추지 않는다 (Nav2 가 엉뚱한 곳에 섬)


def park_command(pose: tuple, goal: tuple, options: ParkOptions) -> tuple:
    """
    (vx m/s, vy m/s, wz rad/s, 도착 여부). 속도는 로봇 기준 (x 앞, y 왼쪽).

    pose, goal: (x m, y m, yaw rad), map 기준. 오차가 max_error_m 를 넘으면 ValueError.
    """
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    distance = math.hypot(dx, dy)
    yaw_error = math.atan2(math.sin(goal[2] - pose[2]), math.cos(goal[2] - pose[2]))
    if distance > options.max_error_m:
        raise ValueError(f'정지점에서 {distance * 100:.0f} cm 떨어져 정밀 주차로 맞출 수 없습니다')
    if distance <= options.tolerance_m and abs(yaw_error) <= options.yaw_tolerance_rad:
        return 0.0, 0.0, 0.0, True
    c, s = math.cos(pose[2]), math.sin(pose[2])
    forward, left = c * dx + s * dy, -s * dx + c * dy
    speed = 0.0
    if distance > options.tolerance_m:
        speed = min(options.max_speed_mps, max(options.min_speed_mps, distance * options.gain_per_sec))
    scale = speed / distance if distance > 1e-9 else 0.0
    rate = 0.0
    if abs(yaw_error) > options.yaw_tolerance_rad:
        rate = math.copysign(min(options.max_yaw_rate_radps, max(0.02, abs(yaw_error) * options.gain_per_sec)),
                             yaw_error)
    return forward * scale, left * scale, rate, False
