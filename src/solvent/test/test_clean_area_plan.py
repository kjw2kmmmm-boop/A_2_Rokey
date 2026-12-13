"""clean_area_plan: 바닥 닦기 경로가 누출을 다 덮고, 몸체에 닿지 않고, 안 되면 거절하는지."""
import math

import numpy as np
import pytest
from solvent.arm.clean_area_plan import (
    area_in_base, CleanOptions, plan_clean, plan_clean_via_home, sweep_lanes,
)
from solvent.arm.leak_inspect_plan import InspectOptions, look_target, plan_look
from solvent.arm.m0609_kinematics import ArmModel, make_pose

MOUNT = [0.3, 0.0, 0.7158]                      # amr_control.yaml
HOME = [0.0, -0.785, -0.785, 0.0, -1.571, 0.0]
SEEDS = [[0.0, 0.2, 1.2, 0.0, 1.5, 0.0], [0.0, 0.2, 1.2, 3.14, -1.5, 0.0],
         [0.0, -0.4, 2.2, 0.0, 1.5, 0.0]]
OPTIONS = CleanOptions()
BASE = np.eye(4)                                # 로봇이 map 원점에서 +x 를 본다


@pytest.fixture(scope='module')
def arm():
    return ArmModel(make_pose(MOUNT), tcp_offset_m=0.19)


def _box(distance, diameter):
    half = diameter / 2.0
    return [(distance - half, -half, distance + half, half)]


def _head_points(arm, path):
    """경유점마다 헤드 밑면 가운데 (x, y, z)."""
    frames = [arm.fk(q) for q in path]
    return np.array([f[:3, 3] + f[:3, 2] * OPTIONS.tool_length_m for f in frames])


@pytest.mark.parametrize('diameter', [0.10, 0.30, 0.45])
def test_sweep_covers_whole_leak_at_working_distance(arm, diameter):
    plan = plan_clean_via_home(arm, BASE, _box(0.80, diameter), HOME, HOME, SEEDS, OPTIONS)
    heads = _head_points(arm, plan.sweep)
    assert heads[:, 2] == pytest.approx(OPTIONS.nozzle_gap_m, abs=0.005)
    half = OPTIONS.head_length_m / 2.0
    grid = np.arange(-diameter / 2.0, diameter / 2.0 + 1e-9, 0.01)
    for dx in grid:
        for dy in grid:
            if math.hypot(dx, dy) <= diameter / 2.0:
                near = (abs(heads[:, 0] - 0.80 - dx) <= half) & (abs(heads[:, 1] - dy) <= 0.035)
                assert near.any(), f'안 닦인 곳 ({dx:.2f}, {dy:.2f})'


def test_goes_through_home_when_look_pose_is_blocked(arm):
    camera = ArmModel(make_pose(MOUNT))
    camera.tcp = make_pose([-0.0115, 0.045, 0.0526], [0.0, 0.0, 0.0, 1.0])
    boxes = _box(0.80, 0.45)
    center, radius = look_target(boxes)
    look = plan_look(camera, BASE, center, HOME, SEEDS, InspectOptions(), 0.0, radius).path[-1]
    plan = plan_clean_via_home(arm, BASE, boxes, look, HOME, SEEDS, OPTIONS)
    assert plan.approach[0] == pytest.approx(look)
    assert plan.sweep_length_m > 0.45


@pytest.mark.parametrize('distance, diameter', [(0.70, 0.45), (2.0, 0.30)])
def test_rejects_when_body_blocks_or_too_far(arm, distance, diameter):
    with pytest.raises(ValueError):
        plan_clean(arm, BASE, _box(distance, diameter), HOME, SEEDS, OPTIONS)


def test_lanes_overlap_and_area_uses_robot_frame():
    lanes = sweep_lanes(0.5, 1.0, OPTIONS)
    assert lanes[0] - 0.12 <= 0.5 and lanes[-1] + 0.12 >= 1.0
    assert all(b - a <= OPTIONS.sweep_step_m + 1e-9 for a, b in zip(lanes[:-1], lanes[1:]))
    turned = make_pose([1.0, 1.0, 0.0], [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)])   # +90도
    area = area_in_base([(0.9, 1.7, 1.1, 1.9)], turned, 0.0)
    assert area == pytest.approx((0.7, 0.9, -0.1, 0.1))


@pytest.mark.parametrize('boxes', [[], [(0.0, 0.0, math.nan, 1.0)], [(1.0, 0.0, 0.5, 1.0)]])
def test_bad_regions_rejected(boxes):
    with pytest.raises(ValueError):
        area_in_base(boxes, BASE, 0.0)
