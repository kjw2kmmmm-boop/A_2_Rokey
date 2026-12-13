"""clean_work_pose (수직 흡입 청소 자리 계산) 오프라인 시험."""
import math
from pathlib import Path

import pytest
from solvent.nav.clean_work_pose import (
    max_cleanable_radius_m, Obstacle, obstacles_from_slots, options_from_params,
    plan_work_poses, spill_from_region, SpillEstimate, WorkPoseOptions,
)
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def _params():
    raw = yaml.safe_load((CONFIG / 'clean_work_pose.yaml').read_text(encoding='utf-8'))
    return raw['clean_work_pose']['ros__parameters']


def test_open_floor_spill_is_straight_ahead_at_reach():
    options = WorkPoseOptions()
    plan = plan_work_poses(SpillEstimate((5.0, 3.5), 0.15), [], robot_xy=(3.0, 3.5),
                           options=options)
    assert plan.poses, plan.reason
    best = plan.poses[0]
    ahead = (best.x_m + options.reach_forward_m * math.cos(best.yaw_rad),
             best.y_m + options.reach_forward_m * math.sin(best.yaw_rad))
    assert ahead == pytest.approx((5.0, 3.5), abs=1e-9)
    assert best.body_spill_gap_m >= options.body_spill_gap_m
    # 장애물이 없으면 가장 가까운 쪽(로봇 쪽)에서 접근한다
    assert best.x_m < 5.0


def test_too_large_spill_is_refused_with_reason():
    options = WorkPoseOptions()
    radius = max_cleanable_radius_m(options) + 0.01
    plan = plan_work_poses(SpillEstimate((5.0, 3.5), radius), [], (3.0, 3.5), options)
    assert not plan.poses
    assert '한계' in plan.reason


def test_default_diameter_030_fits_and_045_does_not():
    options = WorkPoseOptions()
    assert max_cleanable_radius_m(options) >= 0.15
    assert max_cleanable_radius_m(options) < 0.225


def test_spill_in_front_of_ibc_is_approached_from_aisle_side():
    options = WorkPoseOptions()
    ibc = Obstacle('A', (10.4, 6.0), (0.60, 0.50))
    # IBC 남쪽 면(y=5.5) 에서 0.35 m 떨어진 오염
    plan = plan_work_poses(SpillEstimate((10.4, 5.15), 0.15), [ibc], (8.0, 3.5), options)
    assert plan.poses, plan.reason
    for pose in plan.poses:
        assert pose.obstacle_clearance_m >= options.obstacle_clearance_m
        assert pose.arm_clearance_m >= options.arm_obstacle_clearance_m
        assert pose.y_m < 5.15          # 통로 쪽(남쪽)에 선다


def test_spill_touching_ibc_has_no_arm_room():
    options = WorkPoseOptions()
    ibc = Obstacle('A', (10.4, 6.0), (0.60, 0.50))
    # 오염 중심이 IBC 면에서 0.05 m: 팔 구역이 중심 너머 0.10 m 까지라 IBC 와 겹친다
    plan = plan_work_poses(SpillEstimate((10.4, 5.45), 0.05), [ibc], (8.0, 3.5), options)
    assert not plan.poses
    assert '팔-물체' in plan.reason


def test_frame_mismatch_is_rejected():
    with pytest.raises(ValueError):
        plan_work_poses(SpillEstimate((0.0, 0.0), 0.1, frame_id='isaac_usd_world'), [], (0.0, 0.0))


def test_spill_from_region_center_and_radius():
    pts = [(1.0 + 0.2 * math.cos(a), 2.0 + 0.2 * math.sin(a))
           for a in [i * math.pi / 8 for i in range(16)]]
    spill = spill_from_region(pts)
    assert spill.center_xy == pytest.approx((1.0, 2.0), abs=1e-9)
    assert spill.radius_m == pytest.approx(0.2, abs=1e-9)
    assert spill.source == 'wrist_cv'


def test_config_loads_and_facility_slots_build_obstacles():
    params = _params()
    options = options_from_params(params)
    assert options.reach_forward_m == pytest.approx(0.675)
    slots = yaml.safe_load((CONFIG / 'facility_slots.yaml').read_text(encoding='utf-8'))['slots']
    obstacles = obstacles_from_slots(slots, params['ibc_half_size_m'], names=['A', 'N_1'])
    assert sorted(o.name for o in obstacles) == ['A', 'N_1']


def test_bad_config_is_rejected():
    with pytest.raises(ValueError):
        options_from_params({'reach_forward_m': 0.3})
