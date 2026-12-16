"""최종 주행 실행기와 카메라 기록 모니터의 Isaac 없는 시험."""

import json
from math import pi
from types import SimpleNamespace

from isaac_sim.scripts.forklift_camera_monitor import (
    CameraLineMonitor, line_record, MonitorConfig, yaw_from_quaternion,
)
from isaac_sim.scripts.forklift_final_drive import _current_step
import numpy as np
import pytest
from solvent.vision.forklift_line_jog import LineCalibration

CALIBRATION = LineCalibration(require_dashes=True)


def _dashed_line(center_px: int = 160) -> np.ndarray:
    """화면 아래쪽에 세로 노란 점선이 있는 320×240 RGBA 영상."""
    image = np.full((240, 320, 4), 90, np.uint8)
    image[:, :, 3] = 255
    for top in range(110, 240, 20):
        image[top:top + 14, center_px - 5:center_px + 5, :3] = (230, 200, 20)
    return image


def test_centered_dashed_line_is_aligned():
    record = line_record('upper_front', _dashed_line(), CALIBRATION,
                         sim_time_s=1.23456, step='drive:A', pose=(1., 2., 3.))
    assert record['error'] is None
    assert record['line']['aligned'] is True
    assert record['sim_time_s'] == 1.235 and record['pose'] == [1., 2., 3.]


def test_offset_line_is_seen_but_not_aligned():
    record = line_record('rear', _dashed_line(220), CALIBRATION,
                         sim_time_s=0., step='drive:A', pose=None)
    assert record['line'] is not None and record['line']['aligned'] is False
    assert record['pose'] is None


def test_missing_and_bad_frames_are_reported():
    assert line_record('rear', None, CALIBRATION, sim_time_s=0., step='s',
                       pose=None)['error'] == 'no_frame'
    tiny = np.zeros((10, 10, 4), np.uint8)
    assert 'uint8' in line_record('rear', tiny, CALIBRATION, sim_time_s=0., step='s',
                                  pose=None)['error']


def test_yaw_adds_half_turn_for_authored_nose():
    assert yaw_from_quaternion((1., 0., 0., 0.)) == pytest.approx(pi)


def test_monitor_polls_on_period_and_survives_capture_error(tmp_path):
    class Broken:
        def get_rgba(self):
            raise RuntimeError('render product released')

    good = SimpleNamespace(get_rgba=_dashed_line)
    clock = [0.]
    monitor = CameraLineMonitor(
        {'upper_front': good, 'rear': Broken()}, lambda: (1., 2., float('nan')),
        lambda: 'drive:A', lambda: clock[0], tmp_path / 'log.jsonl',
        MonitorConfig(period_sec=0.2))
    monitor.poll()
    clock[0] = 0.1
    monitor.poll()  # 주기 전이라 기록하지 않는다.
    clock[0] = 0.25
    monitor.poll()
    rows = [json.loads(line) for line in (tmp_path / 'log.jsonl').read_text().splitlines()]
    assert len(rows) == 4
    assert rows[0]['line']['aligned'] is True and rows[0]['pose'] is None
    assert rows[1]['error'].startswith('capture:')


def test_monitor_config_rejects_heavy_settings():
    with pytest.raises(ValueError):
        MonitorConfig(period_sec=0.01)
    with pytest.raises(ValueError):
        MonitorConfig(width_px=4000)


def test_current_step_names():
    forklift = SimpleNamespace(_index=0, _task=None)
    assert _current_step(forklift) == 'idle:drive:N_1'
    forklift._task = object()
    forklift._index = 4
    assert _current_step(forklift) == 'drive:A'
    forklift._index = 8
    assert _current_step(forklift) == 'done'


def test_short_timeline_is_extended_once():
    from isaac_sim.scripts.forklift_final_drive import _keep_timeline_running

    class Timeline:
        def __init__(self):
            self.end, self.looping = 1 / 24, True

        def get_start_time(self):
            return 0.

        def get_end_time(self):
            return self.end

        def set_end_time(self, value):
            self.end = value

        def set_looping(self, value):
            self.looping = value

    timeline = Timeline()
    assert _keep_timeline_running(timeline) is True
    assert timeline.end >= 3600 and timeline.looping is False
    assert _keep_timeline_running(timeline) is False
