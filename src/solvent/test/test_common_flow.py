"""solvent.common 흐름 모듈 테스트: state_machine, async_call, payloads, node_runner."""
from enum import Enum

import pytest
from solvent.common import payloads
from solvent.common.async_call import PendingCall
from solvent.common.state_machine import InvalidTransition, RetryCounter, StateMachine


class State(Enum):
    IDLE = 'IDLE'
    MOVING = 'MOVING'
    CLEANING = 'CLEANING'
    ERROR = 'ERROR'


def make_machine(changes: list) -> StateMachine:
    return StateMachine(State.IDLE, {
        State.IDLE: {State.MOVING},
        State.MOVING: {State.CLEANING, State.IDLE},
        State.CLEANING: {State.IDLE},
        State.ERROR: {State.IDLE},
    }, error_state=State.ERROR, on_change=lambda old, new, why: changes.append((old, new, why)))


def test_state_machine_allowed_transition_and_timing():
    changes = []
    sm = make_machine(changes)
    sm.transition(State.MOVING, 10.0, '누출 위치로')
    assert sm.state is State.MOVING
    assert sm.time_in_state(12.5) == pytest.approx(2.5)
    assert changes == [(State.IDLE, State.MOVING, '누출 위치로')]


def test_state_machine_rejects_unlisted_transition():
    changes = []
    sm = make_machine(changes)
    with pytest.raises(InvalidTransition):
        sm.transition(State.CLEANING, 1.0)
    assert sm.state is State.IDLE and changes == []


def test_state_machine_error_reachable_from_anywhere():
    sm = make_machine([])
    sm.transition(State.MOVING, 1.0)
    sm.fail(2.0, '이동 시간 초과')
    assert sm.is_in(State.ERROR)
    assert sm.last_reason == '이동 시간 초과'
    sm.transition(State.IDLE, 3.0, '복구')


def test_retry_counter():
    retry = RetryCounter(max_attempts=3)
    assert retry.record_failure() and retry.record_failure()
    assert not retry.record_failure()
    assert retry.attempts_left == 0
    retry.reset()
    assert retry.attempts_left == 3
    with pytest.raises(ValueError):
        RetryCounter(0)


class FakeFuture:
    def __init__(self):
        self._done, self._result, self._exception, self.cancelled = False, None, None, False

    def finish(self, result=None, exception=None):
        self._done, self._result, self._exception = True, result, exception

    def done(self):
        return self._done

    def result(self):
        return self._result

    def exception(self):
        return self._exception

    def cancel(self):
        self.cancelled = True


def test_pending_call_done():
    future = FakeFuture()
    call = PendingCall(future, now_sec=0.0, timeout_sec=1.0, label='valve_close')
    assert call.poll(0.5) == PendingCall.PENDING
    future.finish(result='ok')
    assert call.poll(0.6) == PendingCall.DONE and call.result == 'ok'
    assert call.poll(5.0) == PendingCall.DONE      # 끝난 상태는 바뀌지 않는다


def test_pending_call_timeout_cancels():
    future = FakeFuture()
    call = PendingCall(future, now_sec=0.0, timeout_sec=1.0, label='valve_close')
    assert call.poll(1.01) == PendingCall.TIMEOUT
    assert future.cancelled and 'valve_close' in call.error
    future.finish(result='늦은 응답')
    assert call.poll(1.5) == PendingCall.TIMEOUT


@pytest.mark.parametrize('result, exception', [(None, None), ('x', RuntimeError('서버 오류'))])
def test_pending_call_failed(result, exception):
    future = FakeFuture()
    call = PendingCall(future, now_sec=0.0, timeout_sec=1.0)
    future.finish(result=result, exception=exception)
    assert call.poll(0.1) == PendingCall.FAILED and call.finished


def test_leak_event_matches_previous_node_format():
    # leak_detector_node 가 바꾸기 전에 직접 만들던 dict 와 같은 내용이어야 한다
    old = {'event_id': 'cv-cctv1-A1-3-12', 'stage': 'detected', 'source': 'cv',
           'camera_id': 'cctv1', 'zone': 'A1', 'x': 3.2, 'y': 5.1, 'first_seen': 12.4,
           'bbox': [1, 2, 3, 4]}
    new = payloads.leak_event('cv-cctv1-A1-3-12', 'A1', payloads.LEAK_STAGE_DETECTED, 'cv',
                              3.2, 5.1, camera_id='cctv1', first_seen=12.4, bbox=[1, 2, 3, 4])
    assert new == old


def test_payload_validation():
    with pytest.raises(ValueError):
        payloads.leak_event(1, 'A', 'unknown', 'cv')
    with pytest.raises(ValueError):
        payloads.tank('A', 'BROKEN', 'A')
    with pytest.raises(ValueError):
        payloads.tank('A', payloads.TANK_FULL, 'A', valve='HALF')
    status = payloads.tank_status([payloads.tank('A', payloads.TANK_INJECTING, 'A', 70.0,
                                                 payloads.VALVE_OPEN)])
    assert status == {'tanks': [{'id': 'A', 'state': 'INJECTING', 'fill': 70.0, 'valve': 'OPEN',
                                 'zone': 'A'}]}
    expected = {'state': 'MOVING', 'task': '주입', 'battery': 82}
    assert payloads.robot_state('MOVING', '주입', 82) == expected


def test_run_node_returns_1_on_config_error():
    node_runner = pytest.importorskip('solvent.common.node_runner')   # ROS 환경에서만

    def bad_node():
        raise ValueError('max_speed_mps 는 0 보다 커야 합니다')

    assert node_runner.run_node(bad_node) == 1
    import rclpy
    assert not rclpy.ok()          # 실패해도 shutdown 까지 정리된다
