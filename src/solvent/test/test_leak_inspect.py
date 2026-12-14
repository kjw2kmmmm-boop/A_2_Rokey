"""누출 확인 계획(leak_inspect_plan)과 손목 카메라 판정(floor_leak_check) 테스트 (ROS·Isaac 없이)."""
import math
from pathlib import Path

import numpy as np
import pytest
from solvent.arm.leak_inspect_plan import (
    aim_pitch_rad, arm_blocks_view, camera_matrix, inspect_stop,
    InspectOptions, look_at, plan_look, view_coverage,
)
from solvent.arm.m0609_kinematics import ArmModel, make_pose, z_rotation
from solvent.vision.floor_leak_check import (
    check_floor_leak, FloorLeakParams, hsv_255, intrinsics_from_aperture, leak_pixel_mask,
    usd_camera_to_optical,
)
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
VIEW_KEYS = ('image_size_px', 'hfov_deg', 'usable_rows_frac', 'edge_margin_px',
             'coverage_margin_m',
             'min_coverage', 'min_camera_distance_m')
# ridgeback_m0609.usd 에서 읽은 link_6 → D455 컬러 광학 프레임 (광학축 = link_6 z, 영상 오른쪽 = -x)
WRIST_CAMERA = np.array([[-1.0, 0.0, 0.0, -0.0115], [0.0, -1.0, 0.0, 0.045],
                         [0.0, 0.0, 1.0, 0.0526], [0.0, 0.0, 0.0, 1.0]])
FLOOR_RGB = (150, 150, 152)
LEAK_RGB = (20, 45, 25)         # 어두운 초록 (팀 오염 에셋 색 계열)


def _amr():
    data = yaml.safe_load((CONFIG / 'amr_control.yaml').read_text())
    return data['amr_control_node']['ros__parameters']


def _inspect():
    data = yaml.safe_load((CONFIG / 'leak_inspect.yaml').read_text())
    return data['leak_inspect']['ros__parameters']


def _options():
    cfg = _inspect()
    view = {k: tuple(cfg[k]) if isinstance(cfg[k], list) else cfg[k] for k in VIEW_KEYS}
    return InspectOptions(standoff_m=cfg['standoff_m'], body_front_m=cfg['body_front_m'],
                          view_backs_m=tuple(cfg['view_backs_m']),
                          view_heights_m=tuple(cfg['view_heights_m']),
                          view_rolls_deg=tuple(cfg['view_rolls_deg']), **view)


# ── 정지점·카메라 자세 ───────────────────────────────────────
def test_inspect_stop_faces_leak_at_standoff():
    options = InspectOptions(standoff_m=0.5, body_front_m=0.466)
    x, y, yaw = inspect_stop((3.25, 5.15), (1.5, 3.5), options)
    assert math.hypot(3.25 - x, 5.15 - y) == pytest.approx(0.966)
    assert yaw == pytest.approx(math.atan2(5.15 - 3.5, 3.25 - 1.5))


def test_inspect_stop_rejects_same_point():
    with pytest.raises(ValueError):
        inspect_stop((1.0, 1.0), (1.0, 1.0))


@pytest.mark.parametrize('roll', [0.0, 90.0, 180.0])
def test_look_at_points_optical_z_at_target(roll):
    pose = look_at((1.0, 0.0, 0.8), (1.3, 0.0, 0.0), roll)
    rot = pose[:3, :3]
    assert np.allclose(rot.T @ rot, np.eye(3))
    assert np.isclose(np.linalg.det(rot), 1.0)
    want = np.array([0.3, 0.0, -0.8]) / np.linalg.norm([0.3, 0.0, -0.8])
    assert np.allclose(rot[:, 2], want)


def test_look_at_roll_zero_keeps_image_upright():
    pose = look_at((0.0, 0.0, 0.8), (0.4, 0.0, 0.0))
    assert abs(pose[2, 0]) < 1e-9          # 영상 오른쪽(x)은 수평
    assert pose[0, 1] < 0.0                # 영상 아래(y)는 로봇(카메라 뒤) 쪽 바닥


@pytest.mark.parametrize('leak, start', [((3.25, 5.15), (1.5, 3.5)), ((6.0, 3.5), (2.0, 3.5)),
                                         ((10.0, 2.0), (8.0, 4.0))])
def test_plan_look_reaches_from_stop(leak, start):
    amr = _amr()
    options = _options()
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']), tcp_offset_m=0.0)
    model.tcp = make_pose((0.0, -0.07, 0.05))         # 손목 옆 카메라라고 가정 (실제 값은 Isaac 에서 읽음)
    x, y, yaw = inspect_stop(leak, start, options)
    base = z_rotation(yaw)
    base[:3, 3] = [x, y, 0.10]
    seeds = np.array(amr['ik_seeds_rad']).reshape(-1, 6)
    home = np.array(amr['home_joints_rad'])
    plan = plan_look(model, base, leak, home, seeds, options)
    camera = base @ model.fk(plan.q)
    assert np.allclose(camera, plan.camera_in_map, atol=3e-3)
    k = camera_matrix(options)                                     # 누출 중심 = 그리퍼가 안 가린 영역 가운데
    u, v = _project(camera, k, (leak[0], leak[1], 0.0))
    assert u == pytest.approx(k[0, 2], abs=3.0)
    assert v == pytest.approx(options.usable_rows_frac * options.image_size_px[1] / 2, abs=3.0)
    assert np.allclose(plan.path[0], home) and np.allclose(plan.path[-1], plan.q)


def test_plan_look_refuses_far_leak():
    amr = _amr()
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']), tcp_offset_m=0.0)
    base = make_pose((0.0, 0.0, 0.10))
    with pytest.raises(ValueError):
        plan_look(model, base, (3.0, 0.0), amr['home_joints_rad'], [], _options())


# ── 영상 판정 ───────────────────────────────────────────────
def _render(camera_usd, width=320, height=240, leak_center=(0.3, 0.05), leak_radius=0.2,
            box=None, stripe_x=None):
    """바닥(z=0) + 어두운 원 누출 (+ 높이 있는 어두운 상자, 노란 줄) 을 광선 추적으로 그린다."""
    k = intrinsics_from_aperture(width, height, 18.0, 36.0)
    optical = usd_camera_to_optical(camera_usd)
    u, v = np.meshgrid(np.arange(width, dtype=float), np.arange(height, dtype=float))
    rays = np.stack([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones_like(u)], axis=-1)
    world = rays @ optical[:3, :3].T
    origin = optical[:3, 3]
    t = -origin[2] / world[..., 2]                       # 광학 z 거리 1 당 → 바닥까지
    hit = origin + world * t[..., None]
    depth = t.copy()                                      # rays 의 z 성분이 1 이라 t = 광학 z 깊이
    rgb = np.zeros((height, width, 3), np.uint8)
    rgb[:] = FLOOR_RGB
    inside = np.hypot(hit[..., 0] - leak_center[0], hit[..., 1] - leak_center[1]) < leak_radius
    rgb[inside] = LEAK_RGB
    if stripe_x is not None:
        rgb[np.abs(hit[..., 0] - stripe_x) < 0.03] = (230, 170, 20)    # 밝은 노란 바닥선
    if box is not None:                                   # 높이 box_h 인 윗면만 (어두운 로봇 부품 흉내)
        (bx, by, half, box_h) = box
        t_top = (box_h - origin[2]) / world[..., 2]
        top = origin + world * t_top[..., None]
        on = (np.abs(top[..., 0] - bx) < half) & (np.abs(top[..., 1] - by) < half) & (t_top > 0)
        rgb[on] = (15, 15, 15)
        depth[on] = t_top[on]
    return rgb, depth, k, optical


def _usd_camera(eye, target):
    """USD 카메라 자세 (-Z 로 target 을 봄)."""
    optical = look_at(eye, target)
    return optical @ np.diag([1.0, -1.0, -1.0, 1.0])


def test_hsv_matches_opencv_ranges():
    h, s, v = hsv_255(np.array([[[255, 255, 0], [0, 0, 255], [128, 128, 128]]], np.uint8))
    assert h[0, 0] == pytest.approx(30.0) and s[0, 0] == pytest.approx(255.0)
    assert h[0, 1] == pytest.approx(120.0)
    assert s[0, 2] == pytest.approx(0.0) and v[0, 2] == pytest.approx(128.0)


def test_yellow_line_excluded_but_dark_brown_kept():
    params = FloorLeakParams()
    rgb = np.array([[[230, 170, 20], [77, 46, 18], list(FLOOR_RGB)]], np.uint8)
    assert leak_pixel_mask(rgb, params).tolist() == [[False, True, False]]


def test_straight_down_view_measures_center_and_area():
    rgb, depth, k, optical = _render(_usd_camera((0.3, 0.05, 1.0), (0.3, 0.0501, 0.0)))
    result = check_floor_leak(rgb, depth, k, optical, expected_xy=(0.4, 0.0))
    assert result.found
    assert np.linalg.norm(np.array(result.center_xy_m) - [0.3, 0.05]) < 0.01
    assert result.area_m2 == pytest.approx(math.pi * 0.2 ** 2, rel=0.06)
    assert result.offset_from_expected_m == pytest.approx(math.hypot(0.1, 0.05), abs=0.01)
    assert not result.touches_edge


def test_slanted_view_measures_center_and_area():
    rgb, depth, k, optical = _render(_usd_camera((-0.3, 0.0, 0.8), (0.3, 0.05, 0.0)))
    result = check_floor_leak(rgb, depth, k, optical)
    assert result.found
    assert np.linalg.norm(np.array(result.center_xy_m) - [0.3, 0.05]) < 0.02
    assert result.area_m2 == pytest.approx(math.pi * 0.2 ** 2, rel=0.08)


def test_dark_object_above_floor_and_yellow_line_ignored():
    rgb, depth, k, optical = _render(_usd_camera((0.3, 0.05, 1.0), (0.3, 0.0501, 0.0)),
                                     leak_radius=0.0, box=(0.3, 0.05, 0.1, 0.2), stripe_x=0.1)
    result = check_floor_leak(rgb, depth, k, optical)
    assert not result.found


def test_no_leak_reports_not_found_and_size_mismatch_raises():
    camera = _usd_camera((0.0, 0.0, 1.0), (0.0, 0.0001, 0.0))
    rgb, depth, k, optical = _render(camera, leak_radius=0.0)
    assert not check_floor_leak(rgb, depth, k, optical).found
    with pytest.raises(ValueError):
        check_floor_leak(rgb[:10], depth, k, optical)


def test_config_detector_matches_params():
    names = set(FloorLeakParams.__dataclass_fields__)
    assert set(_inspect()['detector']) <= names


def test_config_view_keys_match_options():
    assert set(VIEW_KEYS) <= set(InspectOptions.__dataclass_fields__)
    assert set(VIEW_KEYS) <= set(_inspect())


# ── 웅덩이 크기·그리퍼 가림 ─────────────────────────────────
def _project(camera, k, point):
    local = np.linalg.inv(camera) @ np.append(point, 1.0)
    return k[0, 0] * local[0] / local[2] + k[0, 2], k[1, 1] * local[1] / local[2] + k[1, 2]


def test_aim_pitch_puts_leak_in_middle_of_unblocked_rows():
    options = InspectOptions(usable_rows_frac=0.66)
    k = camera_matrix(options)
    camera = look_at((0.0, 0.0, 0.9), (0.3, 0.0, 0.0), 0.0, aim_pitch_rad(options))
    u, v = _project(camera, k, (0.3, 0.0, 0.0))
    assert u == pytest.approx(k[0, 2], abs=0.5)
    assert v == pytest.approx(0.33 * options.image_size_px[1], abs=0.5)


def test_view_coverage_small_vs_large_and_blocked_rows():
    options = InspectOptions()
    k = camera_matrix(options)
    camera = look_at((0.0, 0.0, 1.0), (0.0001, 0.0, 0.0))
    size = options.image_size_px
    assert view_coverage(camera, k, size, (0.0, 0.0), 0.2) == 1.0
    assert view_coverage(camera, k, size, (0.0, 0.0), 1.5) < 0.6
    assert view_coverage(camera, k, size, (0.0, 0.0), 0.4, usable_rows_frac=0.5) < 1.0


@pytest.mark.parametrize('radius', [0.05, 0.25, 0.45])
def test_plan_look_fits_spill_size_with_real_wrist_camera(radius):
    """새 로봇 손목 카메라로, 앞면이 누출 중심에서 0.5 m 일 때 웅덩이(반경+여유)가 가리지 않은 영역에 다 들어온다."""
    amr = _amr()
    options = _options()
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']))
    model.tcp = WRIST_CAMERA
    leak = (2.0, 0.0)
    base = make_pose((leak[0] - 0.5 - options.body_front_m, 0.0, 0.026))
    seeds = np.array(amr['ik_seeds_rad']).reshape(-1, 6)
    plan = plan_look(model, base, leak, amr['home_joints_rad'], seeds, options, 0.0, radius)
    assert plan.coverage >= options.min_coverage
    camera = base @ model.fk(plan.q)
    assert np.allclose(camera, plan.camera_in_map, atol=3e-3)
    k = camera_matrix(options)
    coverage = view_coverage(camera, k, options.image_size_px, leak, radius, 0.0,
                             options.usable_rows_frac, 0.0)
    assert coverage == 1.0
    assert np.linalg.norm(camera[:3, 3] - [leak[0], leak[1], 0.0]) >= options.min_camera_distance_m


def test_bigger_spill_uses_coarser_but_wider_view():
    amr = _amr()
    options = _options()
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']))
    model.tcp = WRIST_CAMERA
    base = make_pose((2.0 - 0.5 - options.body_front_m, 0.0, 0.026))
    seeds = np.array(amr['ik_seeds_rad']).reshape(-1, 6)
    small = plan_look(model, base, (2.0, 0.0), amr['home_joints_rad'], seeds, options, 0.0, 0.05)
    large = plan_look(model, base, (2.0, 0.0), amr['home_joints_rad'], seeds, options, 0.0, 0.45)
    assert large.mm_per_px > small.mm_per_px


def test_leak_split_by_floor_line_is_one_puddle():
    camera = _usd_camera((0.3, 0.05, 1.0), (0.3, 0.0501, 0.0))
    rgb, depth, k, optical = _render(camera, stripe_x=0.3)
    result = check_floor_leak(rgb, depth, k, optical)
    assert result.found and result.candidates == 1
    assert np.linalg.norm(np.array(result.center_xy_m) - [0.3, 0.05]) < 0.01
    hidden = 0.06 * 2 * math.sqrt(0.2 ** 2 - 0.03 ** 2)       # 폭 6 cm 줄이 가린 넓이 (대략)
    assert result.area_m2 == pytest.approx(math.pi * 0.2 ** 2 - hidden, rel=0.08)


def test_leak_larger_than_view_is_marked_cut():
    camera = _usd_camera((0.3, 0.05, 0.6), (0.3, 0.0501, 0.0))
    rgb, depth, k, optical = _render(camera, leak_radius=1.5)
    result = check_floor_leak(rgb, depth, k, optical)
    assert result.found and result.touches_edge


def _wrist_camera_model():
    amr = yaml.safe_load((CONFIG / 'amr_control.yaml').read_text())[
        'amr_control_node']['ros__parameters']
    arm = yaml.safe_load((CONFIG / 'arm_control.yaml').read_text())[
        'arm_control_node']['ros__parameters']
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']))
    model.tcp = make_pose(arm['wrist_camera_xyz_m'], arm['wrist_camera_wxyz'])
    return model, amr


def test_folded_wrist_pose_seen_in_isaac_is_blocked():
    """2026-12-13 Isaac: 이 관절값에서 팔뚝이 렌즈 앞 2~6 cm 에 있어 누출이 안 보였다."""
    model, _ = _wrist_camera_model()
    folded = [-0.085, 1.309, -1.925, -0.024, -2.724, 1.507]
    assert arm_blocks_view(model, folded, (1.06, 0.0, -0.026), 0.3, 0.09)


@pytest.mark.parametrize('distance', [0.8, 0.95, 1.06])
@pytest.mark.parametrize('side', [-0.1, 0.0, 0.1])
@pytest.mark.parametrize('radius', [0.1, 0.2, 0.35])
def test_look_pose_is_never_blocked_by_arm(distance, side, radius):
    model, amr = _wrist_camera_model()
    options = _options()
    seeds = np.array(amr['ik_seeds_rad']).reshape(-1, 6)
    plan = plan_look(model, np.eye(4), (distance, side), amr['home_joints_rad'], seeds, options,
                     -0.026, radius)
    assert not arm_blocks_view(model, plan.q, (distance, side, -0.026), radius, 0.09)
    assert plan.coverage >= options.min_coverage
