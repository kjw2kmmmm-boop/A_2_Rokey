"""손목 카메라 구역 판정(wrist_verify)과 CCTV 바닥 범위 계산 테스트 (ROS 없이)."""
from pathlib import Path

import numpy as np
import pytest
from solvent.vision.leak_color_detector import floor_bounds_from_contour
from solvent.vision.spill_tracker import AreaVerdict, Box
from solvent.vision.wrist_verify import verify_area, VerifyOptions
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'wrist_inspector.yaml'
K = np.array([[300.0, 0.0, 160.0], [0.0, 300.0, 120.0], [0.0, 0.0, 1.0]])
HEIGHT_M = 1.0
# 바닥 1 m 위에서 똑바로 내려다봄: 보이는 바닥은 대략 x ±0.53, y ±0.40 m
CAMERA = np.array([[1.0, 0, 0, 0], [0, -1.0, 0, 0], [0, 0, -1.0, HEIGHT_M], [0, 0, 0, 1.0]])
REGION = Box(-0.15, -0.15, 0.15, 0.15)


def _frame(leak=None):
    """바닥 영상 (rgb, depth). leak = (x, y, 반지름) m 이면 어두운 웅덩이를 그린다."""
    rgb = np.full((240, 320, 3), 150, np.uint8)
    if leak:
        v, u = np.mgrid[0:240, 0:320]
        x, y = (u - 160) / 300.0 * HEIGHT_M, -(v - 120) / 300.0 * HEIGHT_M
        rgb[np.hypot(x - leak[0], y - leak[1]) <= leak[2]] = (20, 45, 25)
    return rgb, np.full((240, 320), HEIGHT_M, np.float32)


def _verify(rgb, depth, region=REGION):
    return verify_area(rgb, depth, K, CAMERA, (region,))


def test_visible_leak_is_remain_with_range():
    result = _verify(*_frame((0.0, 0.0, 0.1)))
    assert result.verdict is AreaVerdict.REMAIN
    assert result.residual_area_m2 == pytest.approx(np.pi * 0.01, rel=0.1)
    box = result.remaining[0]
    assert (box.x_min_m, box.y_max_m) == pytest.approx((-0.1, 0.1), abs=0.03)


def test_clean_floor_is_clean():
    result = _verify(*_frame())
    assert result.verdict is AreaVerdict.CLEAN
    assert result.coverage == pytest.approx(1.0)


def test_hidden_floor_is_unknown_not_clean():
    rgb, depth = _frame()
    depth[:, :160] = 0.4            # 왼쪽 절반을 팔이나 공구가 가림
    result = _verify(rgb, depth)
    assert result.verdict is AreaVerdict.UNKNOWN
    assert result.coverage < 0.6


def test_leak_beside_obstacle_is_still_remain():
    rgb, depth = _frame((0.05, 0.0, 0.08))
    depth[:, :150] = 0.4
    assert _verify(rgb, depth).verdict is AreaVerdict.REMAIN


def test_leak_grown_outside_region_is_found():
    assert _verify(*_frame((0.25, 0.0, 0.06))).verdict is AreaVerdict.REMAIN


def test_region_out_of_view_is_unknown():
    result = _verify(*_frame(), region=Box(3.0, 3.0, 3.3, 3.3))
    assert result.verdict is AreaVerdict.UNKNOWN


def test_config_matches_options():
    params = yaml.safe_load(CONFIG.read_text())['wrist_inspector']['ros__parameters']
    arm = yaml.safe_load((CONFIG.parent / 'arm_control.yaml').read_text())[
        'arm_control_node']['ros__parameters']
    # 바닥 높이는 잰 값이라 코드 기본값이 아니라 팔 노드 설정과 같아야 한다
    expected = dict(VerifyOptions().__dict__, floor_z_m=arm['floor_z_m'])
    for name, value in expected.items():
        assert params[name] == value


@pytest.mark.parametrize('bad', [{'min_coverage': 0.0}, {'max_residual_m2': -1.0},
                                 {'search_margin_m': float('nan')}])
def test_bad_options_rejected(bad):
    with pytest.raises(ValueError):
        VerifyOptions(**bad)


def test_floor_bounds_from_contour():
    # 4 m 높이에서 똑바로 아래를 보는 카메라: 화면 폭 = 바닥 8 m
    camera = {'position_m': (1.0, 2.0, 4.0), 'orientation_wxyz': (1.0, 0.0, 0.0, 0.0),
              'focal_length_mm': 18.0, 'horizontal_aperture_mm': 36.0}
    square = [(0.45, 0.45), (0.55, 0.45), (0.55, 0.55), (0.45, 0.55)]
    assert floor_bounds_from_contour(square, 800, 800, camera) == pytest.approx(
        (0.6, 1.6, 1.4, 2.4))
    assert floor_bounds_from_contour(square[:2], 800, 800, camera) is None
    sideways = {**camera, 'orientation_wxyz': (0.70710678, 0.70710678, 0.0, 0.0)}
    assert floor_bounds_from_contour(square, 800, 800, sideways) is None
