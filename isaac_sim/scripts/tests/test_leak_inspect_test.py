"""leak_inspect_test 의 Isaac 없는 부분: 설정 읽기, 로봇 놓는 자리, 웅덩이 정답, 카메라 고르기, 판정, 경우 목록."""
import math

import numpy as np
import pytest

import leak_inspect_test as t
import valve_test_demo as demo
from solvent.vision import floor_leak_check as vision  # noqa: I100


def test_hue_pairs():
    assert t.hue_pairs([15, 35, 100, 120]) == [[15, 35], [100, 120]]
    assert t.hue_pairs([]) == []
    with pytest.raises(ValueError):
        t.hue_pairs([15])


def test_config_loads_view_settings():
    options, params, settle = t.load_inspect_config(demo._load_arm_config())
    assert options.usable_rows_frac == pytest.approx(0.66)
    assert tuple(options.image_size_px) == (640, 403)
    assert params.exclude_hue_ranges == [[15, 35]]
    assert settle > 0


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, 2.5])
def test_robot_base_pose_puts_front_at_distance(yaw):
    x, y, heading = t.robot_base_pose((4.4, 3.2), 0.5, 0.466, yaw)
    assert math.hypot(4.4 - x, 3.2 - y) == pytest.approx(0.966)
    assert math.atan2(3.2 - y, 4.4 - x) == pytest.approx(yaw)
    assert heading == pytest.approx(yaw)
    assert t.robot_base_pose((4.4, 3.2), 0.5, 0.466, yaw, 30.0)[2] == pytest.approx(yaw + math.radians(30))


def _disc_mesh(cx, cy, r, n=128):
    angles = np.linspace(0, 2 * math.pi, n, endpoint=False)
    points = np.vstack([[cx, cy, 0.0], np.c_[cx + r * np.cos(angles), cy + r * np.sin(angles), np.zeros(n)]])
    quads = np.array([(0, 1 + i, 1 + (i + 1) % n, 1 + (i + 1) % n) for i in range(n)])
    return points, quads


def test_mesh_truth_disc_and_hidden_stripe():
    points, quads = _disc_mesh(1.0, 2.0, 0.2)
    area, center, radius = t.mesh_truth(points, quads)
    assert area == pytest.approx(math.pi * 0.04, rel=0.01)
    assert center == pytest.approx((1.0, 2.0), abs=1e-3)
    assert radius == pytest.approx(0.2, abs=1e-6)
    half, _, _ = t.mesh_truth(points, quads, [(1.0, 9.0, 0.0, 9.0)])      # 오른쪽 반이 표시선 밑
    assert half == pytest.approx(area / 2, rel=0.05)
    assert t.mesh_truth(points, quads[:0])[0] == 0.0


def test_pick_camera_prefers_color_of_new_robot():
    base = '/ridgeback/m0609_rg2_d455/angle_bracket/realsense_d455/RSD455/'
    names = ['Camera_OmniVision_OV9782_Left', 'Camera_OmniVision_OV9782_Color',
             'Camera_OmniVision_OV9782_Right', 'Camera_Pseudo_Depth']
    assert t.pick_camera([base + n for n in names]) == base + 'Camera_OmniVision_OV9782_Color'
    assert t.pick_camera([base + 'Camera_Pseudo_Depth']) == ''


def test_judge_states():
    miss = vision.FloorLeakResult(found=False, message='없음')
    assert t.judge(miss, (0, 0), 0.3)[:2] == (False, 'miss')
    good = vision.FloorLeakResult(found=True, center_xy_m=(0.01, 0.0), area_m2=0.31)
    assert t.judge(good, (0, 0), 0.3)[:2] == (True, 'ok')
    cut = vision.FloorLeakResult(found=True, center_xy_m=(0.0, 0.0), area_m2=0.3, touches_edge=True)
    assert t.judge(cut, (0, 0), 0.3)[:2] == (False, 'cut')
    off = vision.FloorLeakResult(found=True, center_xy_m=(0.2, 0.0), area_m2=0.3)
    assert t.judge(off, (0, 0), 0.3)[:2] == (False, 'off')


def test_make_cases_small_spill_first():
    cases = t.make_cases((0.3, 0.5), (5.0, 20.0))
    assert cases == [(0.3, 5.0, 0.0), (0.5, 5.0, 0.0), (0.3, 20.0, 0.0), (0.5, 20.0, 0.0)]


@pytest.mark.parametrize('name, axis, key', [
    ('dummy_base_prismatic_x_joint', 'X', 'x'),
    ('dummy_base_prismatic_y_joint', 'X', 'y'),        # 새 로봇: y 관절도 축 값이 X
    ('dummy_base_revolute_z_joint', 'X', 'yaw'),
    ('dummy_joint_a', 'Y', 'y'),
])
def test_base_joint_key_uses_name_first(name, axis, key):
    assert demo._base_joint_key(name, axis) == key
