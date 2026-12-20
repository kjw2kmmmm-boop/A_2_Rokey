"""
지게차 윤곽 점 계산 (ROS 비의존). forklift_obstacle_node 가 Nav2 costmap 가상 장애물로 쓴다.

마스터 2D 라이다가 낮은 포크와 지게차 뒤쪽을 제대로 못 봐서 (2026-12-18 Isaac 충돌 2회)
/lift/robot_pose 로 지게차 몸통+포크 사각형 둘레 점을 만든다.
좌표는 pose 와 같은 프레임(map), 길이 m, 각도 rad.
"""
from math import ceil, cos, isfinite, pi, sin


def outline_points(x_m: float, y_m: float, body_yaw_rad: float, *, front_m: float, rear_m: float,
                   half_width_m: float, margin_m: float, spacing_m: float,
                   forward_offset_rad: float = pi) -> list:
    """
    지게차 사각형(여유 포함) 둘레를 spacing_m 간격 점으로 돌려준다. [(x, y), ...].

    body_yaw_rad: 몸통 프림 yaw. forward_offset_rad: 몸통 축에서 앞(포크 방향)까지 각도.
      Isaac 지게차는 몸통 -X 가 앞이라 기본 pi (forklift_cycle._snapshot 의 heading).
    front_m: 몸통 원점에서 포크 끝까지, rear_m: 몸통 원점에서 뒤 끝까지, half_width_m: 옆 반폭.
    """
    values = (x_m, y_m, body_yaw_rad, front_m, rear_m, half_width_m, margin_m, spacing_m,
              forward_offset_rad)
    if not all(isfinite(v) for v in values):
        raise ValueError('지게차 윤곽 값은 유한해야 합니다.')
    if front_m <= 0 or rear_m <= 0 or half_width_m <= 0 or margin_m < 0 or spacing_m <= 0:
        raise ValueError('지게차 크기·간격은 양수, 여유는 0 이상이어야 합니다.')
    heading = body_yaw_rad + forward_offset_rad
    fx, fy = cos(heading), sin(heading)
    lx, ly = -fy, fx
    front, rear, half = front_m + margin_m, -(rear_m + margin_m), half_width_m + margin_m
    corners = [(front, half), (front, -half), (rear, -half), (rear, half)]
    points = []
    for (a_f, a_l), (b_f, b_l) in zip(corners, corners[1:] + corners[:1]):
        length = ((b_f - a_f) ** 2 + (b_l - a_l) ** 2) ** 0.5
        count = max(1, ceil(length / spacing_m))
        for index in range(count):
            t = index / count
            f, side = a_f + (b_f - a_f) * t, a_l + (b_l - a_l) * t
            points.append((x_m + f * fx + side * lx, y_m + f * fy + side * ly))
    return points

