"""밸브 잠그기 경로 계산 (solvent.arm.valve_close_plan, m0609_kinematics) 테스트. ROS 없이 돈다."""
import math
from pathlib import Path

import numpy as np
import pytest
from solvent.arm.m0609_kinematics import ArmModel, axis_angle_matrix, make_pose, rotation_vector
from solvent.arm.valve_close_plan import (
    arm_collides, grasp_frame, load_valves, plan_valve_close, PlanOptions, StagePath,
    tcp_waypoints, turned_frame, valve_from_dict,
)
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
BASE_HEIGHT_M = 0.10            # 바닥 → base_link (main_robot.usd)


def _params() -> dict:
    data = yaml.safe_load((CONFIG / 'amr_control.yaml').read_text(encoding='utf-8'))
    return data['amr_control_node']['ros__parameters']


def _model() -> ArmModel:
    params = _params()
    return ArmModel(make_pose(params['arm_mount_xyz_m']), tcp_offset_m=params['tcp_offset_m'])


def _base_at(stop: tuple) -> np.ndarray:
    x_m, y_m, yaw_rad = stop
    pose = np.eye(4)
    pose[:3, :3] = axis_angle_matrix((0, 0, 1), yaw_rad)
    pose[:3, 3] = (x_m, y_m, BASE_HEIGHT_M)
    return pose


VALVES = load_valves(yaml.safe_load((CONFIG / 'valves.yaml').read_text(encoding='utf-8')))
REACHABLE = [name for name, spec in VALVES.items() if spec.stop is not None]


def test_ik_recovers_fk_pose():
    model = _model()
    q = np.array([0.3, -0.2, 1.4, 0.5, 1.2, -0.4])
    target = model.fk(q)
    solved, pos_err, rot_err = model.ik(target, q + 0.2)
    assert pos_err < 1e-3 and rot_err < 5e-3
    assert np.allclose(model.fk(solved)[:3, 3], target[:3, 3], atol=1e-3)


def test_rotation_vector_matches_axis_angle():
    rot = axis_angle_matrix((1, 2, 2), 0.7)
    assert np.allclose(rotation_vector(rot), np.array([1, 2, 2]) / 3 * 0.7)


def test_valve_file_has_all_valves_with_unit_axes():
    assert len(VALVES) == 16
    assert sum(name.endswith('_Outlet') for name in VALVES) == 8
    assert sum(name.endswith('_Top') for name in VALVES) == 8
    for spec in VALVES.values():
        assert np.isclose(np.linalg.norm(spec.axis), 1.0)
        assert abs(spec.approach @ spec.jaw) < 1e-3


def test_valve_from_dict_rejects_bad_values():
    good = {'pivot_m': [0, 0, 0], 'axis': [0, 0, 1], 'grasp_m': [0.1, 0, 0],
            'approach': [1, 0, 0], 'jaw': [0, 0, 1]}
    assert valve_from_dict('ok', good).close_angle_deg == 90.0
    with pytest.raises(ValueError, match='bad'):
        valve_from_dict('bad', {**good, 'jaw': [1, 0, 0]})           # approach 와 평행
    with pytest.raises(ValueError, match='missing'):
        valve_from_dict('missing', {'pivot_m': [0, 0, 0]})
    with pytest.raises(ValueError):
        load_valves({'valves': {}})


def test_turned_frame_keeps_distance_to_axis_and_rotates_with_handle():
    spec = VALVES['IBC_North_1_Outlet']
    grasp = grasp_frame(spec)
    turned = turned_frame(spec, grasp, math.radians(90))
    radius = np.linalg.norm(grasp[:3, 3] - spec.pivot_m)
    assert np.isclose(np.linalg.norm(turned[:3, 3] - spec.pivot_m), radius)
    # 정면 배출 밸브: 레버(+x)가 로봇 쪽(-y)으로 돈다 → 잡는 점이 로봇 쪽으로 온다
    assert turned[1, 3] < grasp[1, 3] - 0.02


def test_waypoints_go_straight_in_along_approach():
    spec = VALVES['IBC_South_1_Outlet']
    points = tcp_waypoints(spec, PlanOptions())
    pre, last = points['approach'][0], points['approach'][-1]
    assert np.allclose(last[:3, 3], spec.grasp_m)
    direction = (last[:3, 3] - pre[:3, 3]) / np.linalg.norm(last[:3, 3] - pre[:3, 3])
    assert np.allclose(direction, spec.approach, atol=1e-6)
    assert len(points['turn']) == PlanOptions().turn_steps


@pytest.mark.parametrize('valve_id', REACHABLE)
def test_plan_reaches_every_valve_from_its_stop(valve_id):
    params = _params()
    model = _model()
    spec = VALVES[valve_id]
    seeds = [params['ik_seeds_rad'][i:i + 6] for i in range(0, len(params['ik_seeds_rad']), 6)]
    home = params['home_joints_rad']
    plan = plan_valve_close(model, spec, _base_at(spec.stop), home, home, seeds)
    base = _base_at(spec.stop)
    approach_end = plan.stages[0][1][-1]
    tcp_map = base @ model.fk(approach_end)
    assert np.allclose(tcp_map[:3, 3], spec.grasp_m, atol=3e-3)          # 손잡이 무게중심을 잡는다
    turn_end = plan.stages[1][1][-1]
    expected = turned_frame(spec, grasp_frame(spec), math.radians(spec.close_angle_deg))
    assert np.allclose((base @ model.fk(turn_end))[:3, 3], expected[:3, 3], atol=3e-3)
    assert np.allclose(plan.stages[-1][1][-1], home)                     # 끝나면 기본 자세


def test_plan_refuses_when_too_far():
    params = _params()
    spec = VALVES['IBC_North_1_Outlet']
    x_m, y_m, yaw_rad = spec.stop
    home = params['home_joints_rad']
    with pytest.raises(ValueError, match='닿지 않'):
        plan_valve_close(_model(), spec, _base_at((x_m, y_m - 0.8, yaw_rad)), home, home, [])


def test_home_pose_is_clear_of_body():
    params = _params()
    assert not arm_collides(_model(), params['home_joints_rad'], -BASE_HEIGHT_M, PlanOptions())


def test_stage_path_is_smooth_and_speed_limited():
    path = [np.zeros(6), np.r_[0.5, np.zeros(5)], np.r_[1.0, np.zeros(5)]]
    stage = StagePath(path, max_joint_speed_rad_s=0.5)
    assert np.isclose(stage.duration_sec, 3.0)
    assert np.allclose(stage.sample(0.0), path[0])
    assert np.allclose(stage.sample(stage.duration_sec), path[-1])
    times = np.linspace(0.0, stage.duration_sec, 301)
    q = np.array([stage.sample(t)[0] for t in times])
    speed = np.diff(q) / np.diff(times)
    assert speed.max() <= 0.5 + 1e-2 and speed.min() >= -1e-9
    assert np.isclose(stage.sample(stage.duration_sec / 2)[0], 0.5)    # 가운데 경유점에서 멈추지 않음
    with pytest.raises(ValueError):
        StagePath(path, 0.0)
