"""좌우 90도와 적재·시각 입력 실패를 물리 장비 없이 재생한다."""

from dataclasses import replace
from math import atan2, cos, radians, sin

import numpy as np
import pytest

from solvent.vision.forklift_turn_check import _QuarterTurnCheck, TurnFrame, TurnObservation


def _frame(stamp, sequence=None, *, solid=False):
    rgb = np.full((160, 240, 3), 86, dtype=np.uint8)
    for y in range(160):
        if solid or y % 20 < 14:
            rgb[y, 116:124] = (242, 171, 15)
    return TurnFrame('rear', round(stamp * 100) if sequence is None else sequence, stamp, rgb)


def sample(t, yaw_deg, *, load=None, stopped=False, clear=True, frame=None):
    angle = radians(yaw_deg)
    return TurnObservation(t, atan2(sin(angle), cos(angle)), stopped, clear,
                           t, t, t, load, True, frame)


def _run_to_target(direction, load=None):
    sign = 1 if direction == 'left' else -1
    origin = sign * 165
    turn = _QuarterTurnCheck(direction, 0., expected_load_tank_id=load, camera_id='rear')
    for index in range(6):
        action = turn.step(sample(index / 10, origin, stopped=True, load=load), index / 10)
        assert action == ('stop' if index < 5 else direction)
    for index in range(1, 46):
        stamp = .5 + index / 10
        turn.step(sample(stamp, origin + sign * index * 2, load=load), stamp)
    assert turn.progress_deg == pytest.approx(90.)
    assert turn.status == 'settling'
    return turn, origin + sign * 90


@pytest.mark.parametrize('direction', ['left', 'right'])
@pytest.mark.parametrize('load', [None, 'N_1'])
def test_quarter_turn_requires_sustained_stop_and_new_dashed_frame(direction, load):
    turn, target = _run_to_target(direction, load)
    for index in range(1, 8):
        stamp = 5 + index / 10
        frame = _frame(stamp, solid=index == 6)
        turn.step(sample(stamp, target, stopped=True, load=load, frame=frame), stamp)
        assert turn.status == ('complete' if index == 7 else 'settling')


@pytest.mark.parametrize(('data', 'reason'), [
    ({'yaw_deg': 90}, 'yaw_rate_exceeded'),
    ({'yaw_deg': -4, 'spacing': .2}, 'wrong_direction_or_overshoot'),
    ({'yaw_deg': 10, 'spacing': .4}, 'gap_yaw'),
    ({'clear': False}, 'swept_area_not_clear'),
    ({'stale_area': True}, 'stale_area'),
    ({'load': 'N_2'}, 'expected_load_not_stable'),
    ({'stale_load': True}, 'stale_load'),
    ({'unstable': True}, 'expected_load_not_stable'),
])
def test_invalid_loaded_turn_latches_stop(data, reason):
    turn = _QuarterTurnCheck('left', 0., expected_load_tank_id='N_1', camera_id='rear')
    for index in range(6):
        stamp = index / 10
        turn.step(sample(stamp, 0, stopped=True, load='N_1'), stamp)
    stamp = .5 + data.get('spacing', .1)
    bad = sample(stamp, data.get('yaw_deg', 1), clear=data.get('clear', True),
                 load=data.get('load', 'N_1'))
    if data.get('stale_area'):
        bad = replace(bad, area_stamp_sec=0.)
    if data.get('stale_load'):
        bad = replace(bad, load_stamp_sec=0.)
    if data.get('unstable'):
        bad = replace(bad, load_stable=False)
    assert turn.step(bad, stamp) == 'stop'
    assert turn.status == 'failed'
    assert turn.reason == reason
    assert turn.step(sample(stamp + .1, 1, load='N_1'), stamp + .1) == 'stop'


def test_repeated_camera_sequence_does_not_finish_turn():
    turn, target = _run_to_target('left')
    for index in range(1, 9):
        stamp = 5 + index / 10
        turn.step(sample(stamp, target, stopped=True, frame=_frame(stamp, sequence=1)), stamp)
    assert turn.status == 'settling'


def _acceptance_case(case):
    from forklift_turn_vectors import (
        AREA, DIRECTION, GAP, INVALID, ORDER, RATE, rgb_of, STALE, TIMEOUT,
    )

    config = case.cfg
    turn = _QuarterTurnCheck(
        case.direction, case.started_sec, expected_load_tank_id=None,
        camera_id=config['required_camera_id'], timeout_sec=config['timeout_sec'],
        max_age_sec=config['max_age_sec'], max_sample_gap_sec=config['max_sample_gap_sec'],
        max_yaw_rate_radps=radians(config['max_yaw_rate_dps']),
        angle_tolerance_rad=radians(config['angle_tolerance_deg']),
        stop_hold_sec=config['stop_hold_sec'],
        stop_yaw_drift_rad=radians(config['stop_yaw_drift_deg']),
    )
    reasons = {'invalid_yaw_observation': (INVALID, ORDER), 'yaw_rate_exceeded': RATE,
               'swept_area_not_clear': AREA, 'wrong_direction_or_overshoot': DIRECTION,
               'heading_outside_target_after_stop': DIRECTION, 'turn_timeout': TIMEOUT,
               'stop_state_unknown': STALE}
    trace = []
    for row in case.samples:
        frame = row.frame
        observation = TurnObservation(
            row.yaw_stamp, radians(row.yaw_deg) if row.yaw_deg is not None else float('nan'),
            row.stopped, row.clear, row.stopped_stamp, row.clear_stamp, row.now, None, True,
            (TurnFrame(frame.camera_id, frame.seq, frame.stamp, rgb_of(frame.kind))
             if frame else None),
        )
        command = turn.step(observation, row.now)
        reason = turn.reason
        if reason.startswith('stale_'):
            reason = (STALE, ORDER)
        elif reason.startswith('inconsistent_'):
            reason = (ORDER, INVALID)
        elif reason.startswith('gap_'):
            reason = GAP
        else:
            reason = reasons.get(reason, reason)
        trace.append((row, command, turn.status, reason, turn.progress_deg))
    return trace


def test_independent_orca_acceptance_vectors():
    from forklift_turn_vectors import build_vectors, check_vector

    failures = {}
    vectors = build_vectors()
    for vector in vectors:
        errors = check_vector(vector, _acceptance_case(vector), None)
        if errors:
            failures[vector.vid] = errors
    assert len(vectors) == 63
    assert not failures, failures
