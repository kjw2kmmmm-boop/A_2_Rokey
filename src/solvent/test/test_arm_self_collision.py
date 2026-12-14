"""팔 자기충돌 검사(arm_self_collision) 테스트 (ROS·Isaac 없이)."""
import math
from pathlib import Path

import numpy as np
import pytest
from solvent.arm.arm_self_collision import segment_distances, self_clearance_m
from solvent.arm.leak_inspect_plan import InspectOptions, plan_look
from solvent.arm.m0609_kinematics import ArmModel, make_pose
from solvent.arm.valve_close_plan import arm_collides, PlanOptions
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
FLOOR_Z_M = -0.026


def _params(name, node):
    return yaml.safe_load((CONFIG / name).read_text())[node]['ros__parameters']


def _arm():
    amr = _params('amr_control.yaml', 'amr_control_node')
    arm = _params('arm_control.yaml', 'arm_control_node')
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']))
    model.tcp = make_pose(arm['wrist_camera_xyz_m'], arm['wrist_camera_wxyz'])
    return model, amr


def test_segment_distances_cross_parallel_and_end():
    a0 = np.array([[0.0, 0, 0], [0, 0, 0], [0, 0, 0]])
    a1 = np.array([[1.0, 0, 0], [1, 0, 0], [1, 0, 0]])
    b0 = np.array([[0.5, -1.0, 0.2], [0, 0.3, 0], [2, 0, 0]])
    b1 = np.array([[0.5, 1.0, 0.2], [1, 0.3, 0], [3, 0, 0]])
    assert segment_distances(a0, a1, b0, b1) == pytest.approx([0.2, 0.3, 1.0])


def test_home_is_clear_and_isaac_folded_pose_is_not():
    """2026-12-13 Isaac 에서 그리퍼가 앞팔에 겹친 관절값은 걸러야 한다."""
    model, amr = _arm()
    assert self_clearance_m(model, amr['home_joints_rad']) > 0.05
    folded = [-0.085, 1.309, -1.925, -0.024, -2.724, 1.507]
    assert self_clearance_m(model, folded) < 0.0
    assert arm_collides(model, folded, FLOOR_Z_M, PlanOptions())


@pytest.mark.parametrize('distance', [0.8, 1.06, 1.15])
@pytest.mark.parametrize('radius', [0.1, 0.3, 0.42])
def test_look_path_never_hits_itself(distance, radius):
    model, amr = _arm()
    view = _params('leak_inspect.yaml', 'leak_inspect')
    names = set(InspectOptions.__dataclass_fields__) & set(view)
    options = InspectOptions(**{name: view[name] for name in names})
    home = np.array(amr['home_joints_rad'])
    seeds = np.array(amr['ik_seeds_rad']).reshape(-1, 6)
    plan = plan_look(model, np.eye(4), (distance, 0.0), home, seeds, options, FLOOR_Z_M, radius)
    steps = math.ceil(np.abs(plan.q - home).max() / 0.02)
    gaps = [self_clearance_m(model, home + (plan.q - home) * i / steps) for i in range(steps + 1)]
    assert min(gaps) > 0.0
    assert plan.coverage >= options.min_coverage
