"""valve_test_demo 의 순수 계산 테스트 (Isaac 없이): 시험 밸브 3종 배치와 팔 도달."""
import math

import numpy as np
import pytest

import valve_test_demo as demo
from solvent.arm import valve_close_plan as plan_lib  # noqa: I100
from solvent.arm.m0609_kinematics import ArmModel, make_pose, z_rotation  # noqa: I100

BASE_LINK_HEIGHT_M = 0.10      # 계획 계산 때와 같은 가정 (Isaac 에서는 실제 값을 읽는다)
STOPS = [(0.0, 0.0, 0.0), (5.0, -3.0, math.radians(135.0))]


@pytest.fixture(scope='module')
def arm():
    cfg = demo._load_arm_config()
    model = ArmModel(make_pose(cfg['arm_mount_xyz_m']), tcp_offset_m=float(cfg['tcp_offset_m']))
    options = plan_lib.PlanOptions(pre_grasp_m=float(cfg['pre_grasp_m']), turn_steps=int(cfg['turn_steps']),
                                   body_half_m=tuple(cfg['body_half_m']), deck_top_m=float(cfg['deck_top_m']),
                                   body_margin_m=float(cfg['body_margin_m']))
    seeds = np.array(cfg['ik_seeds_rad'], float).reshape(-1, 6)
    return model, options, seeds, np.array(cfg['home_joints_rad'], float)


def test_three_valve_types():
    assert set(demo.VALVE_TYPES) == {'ibc_outlet', 'ibc_top', 'pipe'}


@pytest.mark.parametrize('type_name', list(demo.VALVE_TYPES))
@pytest.mark.parametrize('stop', STOPS)
def test_valve_item_is_valid_and_grasp_is_lever_center(type_name, stop):
    item = demo.valve_item(type_name, stop, f'Test_{type_name}')
    spec = plan_lib.valve_from_dict(f'Test_{type_name}', item)
    lever = np.array(item['lever_dir'])
    # 레버는 회전축에 수직, 손가락은 레버를 가로질러 닫힌다
    assert abs(lever @ spec.axis) < 1e-6
    assert abs(lever @ spec.jaw) < 1e-6
    assert np.allclose(spec.grasp_m, spec.pivot_m + lever * item['lever_len_m'] / 2.0)
    # 정지점이 바뀌어도 정지점 기준 위치는 같다
    local = np.linalg.inv(demo.stop_pose(*stop)) @ np.append(spec.pivot_m, 1.0)
    assert np.allclose(local[:3], demo.VALVE_TYPES[type_name]['pivot_m'])


@pytest.mark.parametrize('type_name', list(demo.VALVE_TYPES))
def test_shape_poses_put_lever_and_stem_in_place(type_name):
    item = demo.valve_item(type_name, STOPS[1], 'x')
    poses = demo.shape_poses(item)
    lever = poses['Lever']
    assert np.allclose(lever[:3, 3], item['grasp_m'])
    assert np.isclose(np.linalg.norm(lever[:3, 0]), item['lever_len_m'])            # 크기 1 큐브의 길이 방향
    assert np.isclose(np.linalg.norm(lever[:3, 1]), demo.LEVER_SECTION_M[0])        # 손가락 사이 폭
    stem = poses['Stem']
    assert np.allclose(stem[:3, 2], item['axis'])                                  # cylinder z = 회전축
    assert np.allclose(stem[:3, 3], np.array(item['pivot_m']) + np.array(item['axis']) * demo.STEM_LENGTH_M / 2)


@pytest.mark.parametrize('type_name', list(demo.VALVE_TYPES))
def test_arm_reaches_every_type_from_its_stop(arm, type_name):
    model, options, seeds, home = arm
    stop = STOPS[1]
    spec = plan_lib.valve_from_dict('t', demo.valve_item(type_name, stop, 't'))
    base = z_rotation(stop[2])
    base[:3, 3] = [stop[0], stop[1], BASE_LINK_HEIGHT_M]
    plan = plan_lib.plan_valve_close(model, spec, base, home, home, seeds, options)
    names = [name for name, _, _ in plan.stages]
    assert names == [plan_lib.STAGE_APPROACHING, plan_lib.STAGE_TURNING, plan_lib.STAGE_RETURNING]
    grasp_q = plan.stages[0][1][-1]
    assert np.linalg.norm((base @ model.fk(grasp_q))[:3, 3] - spec.grasp_m) < 2e-3


def test_unknown_type_rejected():
    with pytest.raises(KeyError):
        demo.valve_item('nope', STOPS[0], 'x')


def test_gripper_tcp_matches_config():
    cfg = demo._load_arm_config()
    g = demo.gripper_geometry(float(cfg['tcp_offset_m']))
    tcp = g.palm_size_m[2] + g.finger_m[2] - demo.TCP_FROM_FINGER_TIP_M
    assert np.isclose(tcp, cfg['tcp_offset_m'])
    # 레버가 벌린 손가락 턱 사이로 들어가고, 닫힘 목표는 레버 안쪽
    assert g.open_m - 2 * g.lip_m[0] > demo.LEVER_SECTION_M[0] + 0.02
    assert demo.LEVER_SECTION_M[0] / 2 - demo.GRIP_SQUEEZE_M < demo.LEVER_SECTION_M[0] / 2
    # 레버 밑면이 턱 위에 온다 (TCP = 레버 가운데)
    assert demo.TCP_FROM_FINGER_TIP_M - demo.LEVER_SECTION_M[1] / 2 > g.lip_m[1]


def test_gripper_too_short_rejected():
    with pytest.raises(ValueError):
        demo.gripper_geometry(0.05)
