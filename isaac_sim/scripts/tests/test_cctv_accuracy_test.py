"""cctv_accuracy_test 의 감지·합치기·표 계산 (Isaac 없이 합성 사진으로)."""
import math
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cctv_accuracy_test as t  # noqa: E402,I100
from solvent.vision.leak_color_detector import project_points  # noqa: E402,I100


def _render(point, calibration, radius=0.2):
    image = np.full((360, 640, 3), 150, np.uint8)
    if point is not None:
        a = np.linspace(0, 2 * math.pi, 60, endpoint=False)
        ring = np.c_[point[0] + radius * np.cos(a), point[1] + radius * np.sin(a), np.zeros(60)]
        px = project_points(ring, 640, 360, **calibration)
        if not np.isnan(px).any():
            cv2.fillPoly(image, [px.round().astype(np.int32)], (15, 30, 10))
    return image


def test_evaluate_recovers_known_positions():
    params, calibration, areas, ring, height = t.load_config()
    points = [(3.1, 5.15), (8.2, 1.85)]
    rows = t.evaluate(points, lambda p: {c: _render(p, calibration[c]) for c in calibration},
                      params, calibration, areas, ring, height)
    for row in rows:
        assert row['estimates'] and row['wrong'] == 0
        # 탱크 몸통에 일부가 가린 카메라는 10 cm 가까이 밀린다. 안 가린 카메라는 거의 정확해야 한다
        errors = [math.dist(e[:2], row['point']) for e in row['estimates'].values()]
        assert min(errors) < 0.02 and max(errors) < 0.10
    assert '평균' in t.report(rows)


def test_no_leak_is_reported_as_missing():
    params, calibration, areas, ring, height = t.load_config()
    rows = t.evaluate([(3.1, 5.15)], lambda p: {c: _render(None, calibration[c]) for c in calibration},
                      params, calibration, areas, ring, height)
    assert rows[0]['estimates'] == {} and rows[0]['fused'] == {}
    assert '감지 0/1' in t.report(rows)


@pytest.mark.parametrize('code', [
    t.SETUP_CODE % {'cameras': t.CAMERA_PRIMS, 'size': t.IMAGE_SIZE_PX}, t.GRAB_CODE % {'cam': 'cctv1'},
    t.DISC_CODE % {'show': True, 'radius': 0.2, 'x': 1.0, 'y': 2.0}, t.CLEANUP_CODE])
def test_remote_code_is_valid_python(code):
    compile(code, 'remote', 'exec')
