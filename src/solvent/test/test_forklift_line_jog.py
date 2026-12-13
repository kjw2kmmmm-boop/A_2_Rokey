"""Isaac 없이 RGB 영상과 입력 시각만으로 지게차 직진 허용을 검증한다."""

import numpy as np
import pytest

from solvent.vision.forklift_line_jog import (
    evaluate_jog, JogRequest, LineCalibration, observe_yellow_line,
)


def image(*, shift=0, slope=0., second=False, blocked=False, color=(242, 171, 15)):
    rgb = np.full((160, 240, 3), 88, dtype=np.uint8)
    for y in range(160):
        center = 120 + shift + round(slope * (y - 110))
        rgb[y, center-4:center+4] = color
    if second:
        rgb[:, 181:189] = color
    if blocked:
        rgb[102:132] = 88
    return rgb


def decision(direction='forward', **overrides):
    inputs = {
        'now_sec': 1.2, 'image_stamp_sec': 1.1, 'image_direction': direction,
        'rgb': image(), 'calibration': LineCalibration(), 'obstacle_clear': True,
        'obstacle_stamp_sec': 1.1,
    }
    return evaluate_jog(JogRequest(direction, 1.), **(inputs | overrides))


def test_straight_forward_and_reverse_require_same_direction_camera():
    assert decision().speed_mps == pytest.approx(.06)
    assert decision('reverse').speed_mps == pytest.approx(-.06)
    assert decision('reverse', image_direction='forward').speed_mps == 0


@pytest.mark.parametrize('overrides', [
    {'now_sec': 2.},
    {'image_stamp_sec': .8},
    {'image_stamp_sec': 1.3},
    {'obstacle_stamp_sec': .8},
    {'obstacle_clear': False},
    {'obstacle_clear': None},
    {'rgb': image(second=True)},
    {'rgb': image(blocked=True)},
    {'rgb': image(shift=20)},
    {'rgb': image(slope=1.)},
])
def test_jog_rejects_ambiguous_unsafe_or_off_center_input(overrides):
    assert decision(**overrides).speed_mps == 0


def test_asset_yellows_are_detected_but_storage_outline_is_ignored():
    for color in [(230, 143, 9), (242, 171, 15)]:
        assert observe_yellow_line(image(color=color), LineCalibration()).aligned
    assert observe_yellow_line(image(color=(184, 201, 204)), LineCalibration()) is None


def test_perspective_dashed_yellow_center_line():
    frame = image()
    for start, end in ((88, 99), (111, 122), (135, 139)):
        frame[start:end] = 88
    assert observe_yellow_line(frame, LineCalibration()).aligned
