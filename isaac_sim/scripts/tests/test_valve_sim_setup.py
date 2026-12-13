"""valve_sim_setup 의 순수 계산·설정 읽기 테스트 (Isaac 없이)."""
import numpy as np
import pytest

import valve_sim_setup as vs


@pytest.mark.parametrize('axis', [(0, 0, -1), (1, 0, 0), (0, 1, 0), (0.6, 0.8, 0)])
def test_axis_frame_puts_joint_x_on_valve_axis(axis):
    frame = vs._axis_frame(np.array([1.0, 2.0, 3.0]), np.array(axis, float))
    rot = frame[:3, :3]
    assert np.allclose(rot.T @ rot, np.eye(3))
    assert np.isclose(np.linalg.det(rot), 1.0)
    assert np.allclose(rot[:, 0], np.array(axis) / np.linalg.norm(axis))
    assert np.allclose(frame[:3, 3], [1, 2, 3])


def test_every_valve_has_sim_settings():
    config = vs._load_config()
    assert len(config['valves']) == 16
    for name, item in config['valves'].items():
        sim = item['sim']
        assert sim['prim'].startswith('/World/') and sim['parts'], name
        assert sim['handle_mass_kg'] > 0, name
        assert 'body0' in sim, name
