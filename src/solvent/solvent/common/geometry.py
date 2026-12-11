"""
좌표·각도 계산 (ROS 없이 쓰는 순수 함수). 단위: m, rad, 쿼터니언 순서는 함수 이름에 적었다.

여러 기능이 같은 계산을 각자 만들지 않도록 모았다.
  - nav: 쿼터니언 → yaw, 각도 차이(-π~π), 목표까지 거리·방향, 로봇 → 월드 속도 회전, 속도 제한
  - vision: 카메라 자세(쿼터니언) → 회전 행렬
  - arm/task_manager: 목표 자세 yaw ↔ 쿼터니언
ROS 메시지를 다루는 래퍼는 ros_msgs.py 에 있다.
"""
import math

import numpy as np


def normalize_angle(angle_rad: float) -> float:
    """각도를 -π ~ π 로 접는다 (두 방향의 차이를 구할 때 꼭 거친다)."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def angle_difference(target_rad: float, current_rad: float) -> float:
    """현재 각도에서 목표 각도까지 가장 짧게 도는 각도를 구한다 (rad, -π ~ π, + 는 반시계)."""
    return normalize_angle(target_rad - current_rad)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """쿼터니언 (x, y, z, w) → z 축 회전각 yaw (rad). ROS geometry_msgs 순서."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_quaternion(yaw_rad: float) -> tuple:
    """Yaw (z 축 회전각, rad) → 쿼터니언 (x, y, z, w). 평면 이동 로봇의 목표 자세용."""
    half = yaw_rad / 2.0
    return 0.0, 0.0, math.sin(half), math.cos(half)


def quaternion_wxyz_to_matrix(orientation_wxyz: tuple) -> np.ndarray:
    """
    쿼터니언 (w, x, y, z) → 3x3 회전 행렬. USD·Isaac 순서 (w 가 앞).

    ROS 메시지 순서 (x, y, z, w) 와 다르므로 넘기기 전에 순서를 확인한다.
    """
    w, x, y, z = orientation_wxyz
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def distance_2d(x1_m: float, y1_m: float, x2_m: float, y2_m: float) -> float:
    """평면 두 점 사이 거리 (m)."""
    return math.hypot(x2_m - x1_m, y2_m - y1_m)


def heading_to(from_x_m: float, from_y_m: float, to_x_m: float, to_y_m: float) -> float:
    """From 점에서 to 점을 바라보는 방향 (rad, x 축 기준 반시계)."""
    return math.atan2(to_y_m - from_y_m, to_x_m - from_x_m)


def rotate_2d(x: float, y: float, angle_rad: float) -> tuple:
    """평면 벡터를 angle 만큼 회전. 로봇 기준 속도 → 월드 기준 속도 변환에 쓴다 (angle = 로봇 yaw)."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return x * c - y * s, x * s + y * c


def clamp(value: float, low: float, high: float) -> float:
    """Value 를 [low, high] 로 자른다."""
    return max(low, min(high, value))


def limit_norm_2d(x: float, y: float, max_norm: float) -> tuple:
    """평면 벡터 크기가 max_norm 을 넘으면 방향은 그대로 두고 크기만 줄인다 (속도 제한)."""
    norm = math.hypot(x, y)
    if norm <= max_norm or norm == 0.0:
        return x, y
    ratio = max_norm / norm
    return x * ratio, y * ratio
