"""
task_manager_node 입력 검사·시계 감시 시험 (2차 평가 C, D, G).

노드가 쓰는 판단 로직만 ROS 없이 시험한다.
"""

import json

import pytest
from solvent.task_manager.node_guards import (
    ClockEvent,
    ClockWatch,
    parse_leak_event,
    RepeatLimiter,
)


def _event(**fields) -> str:
    data = {'stage': 'detected', 'event_id': 'e1', 'x': 1.0, 'y': 2.0}
    data.update(fields)
    return json.dumps(data)


def test_valid_leak_event_is_parsed() -> None:
    event = parse_leak_event(_event(source='cctv_ne', zone='N1'))
    assert event is not None
    assert (event.event_id, event.x_m, event.y_m, event.source) == ('e1', 1.0, 2.0, 'cctv_ne')


def test_other_stages_are_ignored() -> None:
    assert parse_leak_event(_event(stage='resolved')) is None


@pytest.mark.parametrize('text', [
    '[1, 2]',                      # 배열 (예전: AttributeError로 노드 종료)
    'null',
    '"text"',
    'not json',
    _event(x=None),                # 위치 없는 유출 (1차 보류)
    _event(x='1.0'),
    _event(x=True),
    _event(event_id=''),
    _event(event_id=None),
])
def test_malformed_leak_event_raises_value_error(text: str) -> None:
    with pytest.raises(ValueError):
        parse_leak_event(text)


def test_non_finite_coordinates_are_rejected() -> None:
    # json.dumps는 NaN을 그대로 쓰므로 json.loads가 float('nan')을 만든다.
    for value in ('NaN', 'Infinity', '-Infinity'):
        text = ('{"stage": "detected", "event_id": "e1", "x": %s, "y": 0}' % value)
        with pytest.raises(ValueError):
            parse_leak_event(text)


def test_clock_watch_waits_for_first_clock() -> None:
    watch = ClockWatch(stall_timeout_sec=2.0, rewind_tolerance_sec=1.0)
    assert watch.update(0.0, 100.0) == ClockEvent.WAITING
    assert watch.update(5.0, 100.1) == ClockEvent.OK


def test_clock_watch_detects_stall_by_steady_time() -> None:
    watch = ClockWatch(stall_timeout_sec=2.0, rewind_tolerance_sec=1.0)
    assert watch.update(10.0, 0.0) == ClockEvent.OK
    assert watch.update(10.0, 1.9) == ClockEvent.OK
    assert watch.update(10.0, 2.0) == ClockEvent.STALLED
    assert watch.update(10.1, 2.1) == ClockEvent.OK      # 다시 흐르면 정상


def test_clock_watch_detects_rewind_once_then_rebases() -> None:
    watch = ClockWatch(stall_timeout_sec=2.0, rewind_tolerance_sec=1.0)
    assert watch.update(100.0, 0.0) == ClockEvent.OK
    assert watch.update(99.5, 0.1) == ClockEvent.OK       # 허용 오차 안
    assert watch.update(3.0, 0.2) == ClockEvent.REWOUND   # Isaac Stop/Play
    assert watch.update(3.1, 0.3) == ClockEvent.OK


def test_repeat_limiter_throttles_fallback_requests() -> None:
    limiter = RepeatLimiter(1.0)
    assert limiter.ready(0.0)
    assert not limiter.ready(0.5)
    assert limiter.ready(1.0)


@pytest.mark.parametrize('bad', [0.0, -1.0, float('nan'), float('inf')])
def test_invalid_periods_are_rejected(bad: float) -> None:
    with pytest.raises(ValueError):
        ClockWatch(bad, 1.0)
    with pytest.raises(ValueError):
        RepeatLimiter(bad)
