"""
isaac_common 중 Isaac 없이 도는 부분 테스트 (일반 python3 + numpy + pytest).

실행: cd isaac_sim/scripts && python3 -m pytest tests -q
Isaac(pxr·omni)이 필요한 함수는 여기서 검사하지 못한다 → Isaac Script Editor 에서 직접 확인.
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from isaac_common import ros2_bridge, transform_utils as T  # noqa: E402


@pytest.mark.parametrize('seed', range(20))
def test_quaternion_round_trip(seed):
    q = np.random.default_rng(seed).normal(size=4)
    r = T.quat_wxyz_to_rot(q)
    assert np.allclose(r @ r.T, np.eye(3))
    assert np.allclose(T.quat_wxyz_to_rot(T.rot_to_quat_wxyz(r)), r)


def test_relative_pose():
    a = T.make_pose((1, 2, 3), (0.9, 0.1, 0.2, 0.3))
    b = T.make_pose((0, 1, 0), (0.5, 0.5, 0.5, 0.5))
    assert np.allclose(a @ T.relative_pose(a, b), b)


def test_rotation_vector_handles_half_turn():
    flip = T.axis_rotation('X', np.pi)[:3, :3]
    assert np.linalg.norm(T.rotation_vector(flip)) == pytest.approx(np.pi)   # 0 이 되면 안 된다
    assert np.allclose(T.rotation_vector(np.eye(3)), 0.0)


def _check_graph(edits):
    names = [name for name, _type in edits['create']]
    assert len(names) == len(set(names)), '노드 이름 중복'
    for out, inp in edits['connect']:
        assert out.split('.')[0] in names and inp.split('.')[0] in names
    for key, _value in edits['values']:
        assert key.split('.')[0] in names


def test_camera_and_clock_graph():
    cams = {'cctv/nw': '/World/CCTV/CCTV_NW/Camera', 'rgb_wrist': '/ridgeback/wrist/Camera'}
    edits = ros2_bridge.add_clock_publisher(
        ros2_bridge.add_camera_publishers(ros2_bridge.base_edits(), cams, 640, 360, 14))
    _check_graph(edits)
    values = dict(edits['values'])
    assert values['Rgb_cctv_nw.inputs:topicName'] == 'cctv/nw/image_raw'
    assert values['Info_rgb_wrist.inputs:topicName'] == 'rgb_wrist/camera_info'
    assert values['Render_cctv_nw.inputs:cameraPrim'] == '/World/CCTV/CCTV_NW/Camera'
    assert 'Render_cctv_nw.inputs:cameraPrim'.endswith(ros2_bridge.PATH_INPUT_SUFFIXES)
    assert ('PublishClock', ros2_bridge.NODE_PUBLISH_CLOCK) in edits['create']


def test_base_edits_are_fresh_copies():
    a = ros2_bridge.base_edits()
    a['create'].append(('X', 'y'))
    assert ('X', 'y') not in ros2_bridge.base_edits()['create']
