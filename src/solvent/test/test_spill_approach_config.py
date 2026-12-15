"""spill_approach.yaml 이 원본 주행 설정·청소 거리 설정과 어긋나지 않는지 확인한다."""
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def _params(name: str) -> dict:
    return next(iter(yaml.safe_load((CONFIG / name).read_text()).values()))['ros__parameters']


def test_stop_tolerance_fits_start_check_and_clean_range():
    """노드 시작 검사를 통과하고, 허용한 자리에서는 바로 청소할 수 있으며 누출을 밟지 않는다."""
    approach = {**_params('spill_navigation.yaml'), **_params('spill_approach.yaml')}
    response = _params('leak_response.yaml')
    tolerance = approach['fine_tolerance_m']
    assert approach['radius_m'] + tolerance <= approach['max_reach_m'] + 1e-9
    assert tolerance < response['distance_tolerance_m']
    closest = response['clean_distance_m'] - tolerance
    leak_radius = response['max_clean_diameter_m'] / 2
    assert closest - approach['body_half_m'][0] - leak_radius > approach['adjust_gap_m']


def test_isaac_stop_distances_are_accepted():
    """2026-12-14 Isaac 에서 멈춘 거리 (목표 0.80 m)."""
    tolerance = _params('spill_approach.yaml')['fine_tolerance_m']
    assert all(abs(d - 0.80) < tolerance for d in (0.785, 0.792, 0.781, 0.785, 0.785, 0.776))
