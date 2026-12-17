"""밸브 정지점 정밀 주차 계산 시험."""
import math

import pytest
from solvent.arm.fine_park import park_command, ParkOptions

OPTIONS = ParkOptions()


def _drive(pose, goal, steps=2000, dt=0.05):
    """명령대로 움직였을 때 도착하는지 (로봇 기준 속도를 map 으로 적분)."""
    x, y, yaw = pose
    for _ in range(steps):
        vx, vy, wz, done = park_command((x, y, yaw), goal, OPTIONS)
        if done:
            return (x, y, yaw)
        x += (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt
        y += (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt
        yaw += wz * dt
    raise AssertionError('도착하지 못함')


@pytest.mark.parametrize('error', [(0.2, 0.0, 0.0), (-0.05, 0.12, 0.2), (0.0, 0.0, -0.24), (0.003, 0.004, 0.0)])
def test_reaches_the_stop_within_tolerance(error):
    """Nav2 가 남긴 오차에서 출발해 1 cm·1° 안에 선다."""
    goal = (5.55, 4.80, math.pi)
    end = _drive((goal[0] + error[0], goal[1] + error[1], goal[2] + error[2]), goal)
    assert math.hypot(end[0] - goal[0], end[1] - goal[1]) <= OPTIONS.tolerance_m
    assert abs(math.remainder(end[2] - goal[2], 2 * math.pi)) <= OPTIONS.yaw_tolerance_rad


def test_speed_is_limited_and_far_errors_are_refused():
    """속도 한계를 넘지 않고, 너무 멀면 맞추지 않는다."""
    vx, vy, wz, _ = park_command((0.0, 0.0, 0.0), (0.25, 0.1, 1.0), OPTIONS)
    assert math.hypot(vx, vy) <= OPTIONS.max_speed_mps + 1e-9 and abs(wz) <= OPTIONS.max_yaw_rate_radps
    with pytest.raises(ValueError, match='정밀 주차'):
        park_command((0.0, 0.0, 0.0), (0.5, 0.0, 0.0), OPTIONS)
