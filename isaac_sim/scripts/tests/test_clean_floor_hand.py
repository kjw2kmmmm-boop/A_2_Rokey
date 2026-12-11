"""
clean_floor_plan 의 손(Allegro Hand) 계산 테스트 (일반 python3 + numpy + pytest).

실행: cd isaac_sim/scripts && python3 -m pytest tests -q
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import clean_floor_plan as plan_lib  # noqa: E402


def test_axis_vector():
    assert np.allclose(plan_lib.axis_vector('-x'), [-1, 0, 0])
    assert np.allclose(plan_lib.axis_vector(' +Z '), [0, 0, 1])
    for bad in ('x', '+w', '++x', ''):
        with pytest.raises(ValueError):
            plan_lib.axis_vector(bad)


def test_hand_tcp_follows_planner_convention():
    tcp = plan_lib.hand_tcp_in_palm('-x', '+y', (-0.045, 0.0, 0.03))
    rot = tcp[:3, :3]
    assert np.allclose(rot.T @ rot, np.eye(3))
    assert np.isclose(np.linalg.det(rot), 1.0)
    assert np.allclose(rot[:, 2], [-1, 0, 0])      # z = 손바닥이 바라보는 방향 (다가가는 방향)
    assert np.allclose(rot[:, 1], [0, 1, 0])       # y = 손잡이 축
    assert np.allclose(tcp[:3, 3], [-0.045, 0.0, 0.03])


def test_hand_tcp_rejects_parallel_axes():
    with pytest.raises(ValueError):
        plan_lib.hand_tcp_in_palm('+x', '-x', (0, 0, 0))


def test_connected_bodies_stops_at_arm():
    pairs = [('link_5', 'link_6'), ('link_6', 'palm'), ('palm', 'index_0'), ('index_0', 'index_1'),
             ('base', 'link_5')]
    found = plan_lib.connected_bodies(pairs, 'link_6', blocked={'link_5', 'base'})
    assert found == {'link_6', 'palm', 'index_0', 'index_1'}


def test_chain_transform_both_directions():
    a_to_b = plan_lib.make_pose((0.0, 0.0, 0.1))
    c_to_b = plan_lib.make_pose((0.05, 0.0, 0.0))            # 관절이 c → b 방향으로 정의된 경우
    edges = [('a', 'b', a_to_b), ('c', 'b', c_to_b)]
    a_to_c = plan_lib.chain_transform(edges, 'a', 'c')
    assert np.allclose(a_to_c, a_to_b @ np.linalg.inv(c_to_b))
    assert np.allclose(plan_lib.chain_transform(edges, 'a', 'a'), np.eye(4))
    assert plan_lib.chain_transform(edges, 'a', 'missing') is None


def test_hand_joint_targets_rules_and_limits():
    limits = {'thumb_joint_0': (15.0, 80.0), 'thumb_joint_1': (-10.0, 66.0),
              'index_joint_0': (-27.0, 27.0), 'index_joint_1': (-11.0, 92.0), 'other': (5.0, 10.0)}
    rules = [('thumb_joint_0', 90.0), ('thumb_joint_.*', 40.0), ('.*_joint_0', 0.0), ('.*_joint_.*', 55.0)]
    got = plan_lib.hand_joint_targets(limits, rules)
    assert got == {'thumb_joint_0': 80.0,      # 상한으로 잘림
                   'thumb_joint_1': 40.0,
                   'index_joint_0': 0.0,
                   'index_joint_1': 55.0,
                   'other': 5.0}               # 맞는 규칙 없음 → 0° → 하한으로 잘림


def test_arm_model_tcp_pose_option():
    joints, mount = plan_lib.default_m0609_joints(), plan_lib.default_mount()
    q = [0.1, -0.3, 1.2, 0.2, 0.9, -0.4]
    old = plan_lib.ArmModel(mount, joints, 0.15)
    same = plan_lib.ArmModel(mount, joints, tcp_pose=plan_lib.make_pose((0.0, 0.0, 0.15)))
    assert np.allclose(old.fk(q), same.fk(q))           # 기존 동작 유지
    custom = plan_lib.make_pose((0.01, 0.02, 0.2))
    model = plan_lib.ArmModel(mount, joints, tcp_pose=custom)
    assert np.allclose(model.fk(q), model.link_frames(q)[6] @ custom)
