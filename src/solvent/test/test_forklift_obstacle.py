"""지게차 가상 장애물: 윤곽 점 계산과 Nav2 임시 설정 병합."""
from importlib import util
from math import pi
from pathlib import Path

import pytest
import yaml
from solvent.nav.forklift_outline import outline_points

DIMS = dict(front_m=1.72, rear_m=0.71, half_width_m=0.46, margin_m=0.15, spacing_m=0.05)


def _bounds(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return min(xs), max(xs), min(ys), max(ys)


def test_west_facing_park_covers_forks_and_rear():
    """대기 위치 (2.4, 3.5) 서쪽 보기: 몸통 yaw 0 이면 앞(-X)이 서쪽. 포크 끝 0.53, 뒤 끝 3.26 m."""
    x0, x1, y0, y1 = _bounds(outline_points(2.4, 3.5, 0.0, **DIMS))
    assert x0 == pytest.approx(2.4 - 1.72 - 0.15, abs=1e-6)
    assert x1 == pytest.approx(2.4 + 0.71 + 0.15, abs=0.06)
    assert y0 == pytest.approx(3.5 - 0.61, abs=0.06) and y1 == pytest.approx(3.5 + 0.61, abs=0.06)


def test_rotation_and_spacing():
    points = outline_points(0.0, 0.0, pi / 2, **DIMS)    # 앞이 -y
    x0, x1, y0, y1 = _bounds(points)
    assert y0 == pytest.approx(-1.87, abs=1e-6) and y1 == pytest.approx(0.86, abs=0.06)
    assert x1 - x0 == pytest.approx(1.22, abs=0.06)
    perimeter = 2 * (2.73 + 1.22)
    assert perimeter / 0.05 <= len(points) <= perimeter / 0.05 + 4


@pytest.mark.parametrize('bad', [dict(front_m=0.0), dict(spacing_m=-1.0), dict(margin_m=-0.1)])
def test_bad_dims_raise(bad):
    with pytest.raises(ValueError):
        outline_points(0.0, 0.0, 0.0, **{**DIMS, **bad})
    with pytest.raises(ValueError):
        outline_points(float('nan'), 0.0, 0.0, **DIMS)


def test_launch_adds_marking_only_source_to_both_costmaps():
    path = Path(__file__).resolve().parents[1] / 'launch' / 'leak_response_isaac.launch.py'
    spec = util.spec_from_file_location('leak_isaac_launch', path)
    module = util.module_from_spec(spec)
    spec.loader.exec_module(module)
    source = Path(__file__).resolve().parents[1] / 'config' / 'ridgeback_nav2_spill_test.yaml'
    params = yaml.safe_load(source.read_text(encoding='utf-8'))
    module._add_forklift_source(params)
    module._add_forklift_source(params)                  # 두 번 불러도 한 번만 들어간다
    for costmap in ('local_costmap', 'global_costmap'):
        layer = params[costmap][costmap]['ros__parameters']['obstacle_layer']
        assert layer['observation_sources'].split() == ['scan', 'forklift']
        assert layer['forklift']['marking'] is True and layer['forklift']['clearing'] is False
        assert layer['scan']['topic'] == '/scan_corrected'   # 라이다 소스는 그대로
