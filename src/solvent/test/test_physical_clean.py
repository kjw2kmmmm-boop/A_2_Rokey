"""실제 도구 청소(physical_clean)의 범위 계산과 진행 판단 테스트 (ROS·Isaac 없이)."""
import json
import math

import numpy as np
import pytest
from solvent.arm.m0609_kinematics import make_pose
from solvent.arm.physical_clean import head_center_area, parse_state, PhysicalCleanJob

HEAD = {'head_length_m': 0.24, 'head_width_m': 0.07, 'margin_m': 0.03}


def _job(**limits):
    values = {'accept_timeout_sec': 5.0, 'state_timeout_sec': 10.0, 'timeout_sec': 100.0, **limits}
    return PhysicalCleanJob('a', [0.7, -0.1, 0.9, 0.1], [0.0] * 6, 0.0, **values)


def _state(stage, job_id='a', safe=True):
    return parse_state(json.dumps({'id': job_id, 'stage': stage, 'progress': 0.5,
                                   'message': '이유', 'safe_to_move': safe}))


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, math.pi])
def test_head_covers_whole_leak_for_any_robot_heading(yaw):
    """로봇 앞 0.8 m 의 0.3 m 누출: 헤드가 범위 끝에 있을 때 누출 끝 + 여유까지 닿는다."""
    base = make_pose((2.0, 3.0, 0.0), (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
    center = (base @ np.array([0.8, 0.0, 0.0, 1.0]))[:2]
    box = (*(center - 0.15), *(center + 0.15))
    x_min, y_min, x_max, y_max = head_center_area([box], base, **HEAD)
    assert (x_min - 0.12, x_max + 0.12) == pytest.approx((0.8 - 0.18, 0.8 + 0.18))
    assert (y_min - 0.035, y_max + 0.035) == pytest.approx((-0.18, 0.18))


def test_small_leak_still_gives_valid_area():
    x_min, y_min, x_max, y_max = head_center_area([(0.79, -0.01, 0.81, 0.01)], np.eye(4), **HEAD)
    assert x_min < 0.8 < x_max and y_min < 0.0 < y_max


@pytest.mark.parametrize('boxes', [[], [(0.0, 0.0, float('nan'), 1.0)]])
def test_bad_boxes_are_rejected(boxes):
    with pytest.raises(ValueError):
        head_center_area(boxes, np.eye(4), **HEAD)


def test_job_finishes_only_on_its_own_state():
    job = _job()
    job.on_state(_state('DONE', job_id='다른 요청'), 1.0)
    assert not job.finished
    job.on_state(_state('CLEANING'), 1.0)
    assert not job.finished and job.problem(2.0) is None
    job.on_state(_state('DONE'), 3.0)
    assert job.finished and job.problem(1000.0) is None


def test_job_reports_every_way_to_fail():
    assert '답하지 않음' in _job().problem(5.1)
    stale = _job()
    stale.on_state(_state('CLEANING'), 1.0)
    assert stale.problem(10.9) is None and '끊김' in stale.problem(11.1)
    slow = _job(timeout_sec=20.0)
    slow.on_state(_state('CLEANING'), 19.0)
    assert 'TIMEOUT' in slow.problem(20.5)
    failed = _job()
    failed.on_state(_state('FAILED'), 1.0)
    assert failed.finished and '이유' in failed.problem(1.0)


@pytest.mark.parametrize('text', ['[]', '{}', '{"safe_to_move": 1}', '글자'])
def test_bad_state_is_rejected(text):
    with pytest.raises(ValueError):
        parse_state(text)
