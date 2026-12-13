"""
task_manager_node의 고장 잠금·액션 수락·시계 처리 시험 (rclpy 실행 없이 가짜 객체로).

3차 평가 동료 C-2, 냉정함 N3, 비평가 X4: 노드 쪽 안전 경로는 실제 ROS 없이 시험되지 않았다.
노드 객체를 __init__ 없이 만들고 필요한 속성만 가짜로 채워 메서드 하나씩 확인한다.
solvent_interfaces가 없는 환경(ROS 미소싱)에서는 건너뛴다.
"""

import pytest

pytest.importorskip('solvent_interfaces')
pytest.importorskip('rclpy')

from solvent.task_manager.node_guards import ClockEvent  # noqa: E402
from solvent.task_manager.normal_controller import RunState  # noqa: E402
from solvent.task_manager.safety_supervisor import SafetyMode  # noqa: E402
from solvent.task_manager.task_manager_node import TaskManagerNode  # noqa: E402


class _Logger:
    def __init__(self) -> None:
        self.lines: list[tuple[str, str]] = []

    def __getattr__(self, level):
        return lambda message, **_: self.lines.append((level, message))


class _Future:
    def __init__(self, value=None) -> None:
        self.value = value
        self.callbacks: list = []

    def result(self):
        return self.value

    def add_done_callback(self, callback) -> None:
        self.callbacks.append(callback)


class _Handle:
    def __init__(self, accepted: bool = True) -> None:
        self.accepted = accepted
        self.cancelled = 0
        self.result_future = _Future()

    def cancel_goal_async(self) -> None:
        self.cancelled += 1

    def get_result_async(self) -> _Future:
        return self.result_future


class _ActionClient:
    def __init__(self) -> None:
        self.goal_future = _Future()

    def server_is_ready(self) -> bool:
        return True

    def send_goal_async(self, goal) -> _Future:
        return self.goal_future


class _Supervisor:
    def __init__(self, mode: SafetyMode) -> None:
        self.mode = mode


class _Controller:
    def __init__(self, state: RunState) -> None:
        self.state = state


class _Core:
    def __init__(self, mode: SafetyMode = SafetyMode.CLEAR, rewind_ok: bool = True,
                 run_state: RunState = RunState.RUNNING) -> None:
        self.supervisor = _Supervisor(mode)
        self.controller = _Controller(run_state)
        self.calls: list[str] = []
        self.stops: list[str] = []
        self.rewind_ok = rewind_ok
        self.run_id = 'run'

    def stop(self, now, reason) -> tuple[bool, str]:
        self.stops.append(reason)
        return True, ''

    def start(self, now) -> tuple[bool, str]:
        self.calls.append('start')
        return True, ''

    def emergency_stop(self, now) -> tuple[bool, str]:
        self.calls.append('emergency_stop')
        return True, ''

    def restart_after_clock_reset(self, now) -> tuple[bool, str]:
        return (True, 'run-r1') if self.rewind_ok else (False, '사건 열림')


def _node(core=None) -> TaskManagerNode:
    node = TaskManagerNode.__new__(TaskManagerNode)
    logger = _Logger()
    node.get_logger = lambda: logger
    node.core = core
    node._faulted = False
    node._clock_stalled = False
    node._goal_handles = {}
    node._pending_goals = set()
    node._cancel_on_accept = {}
    node._fallback_count = 0
    node._now = lambda: 10.0
    node.fallback_calls = 0

    def fallback() -> None:
        node.fallback_calls += 1
    node._fallback_stop = fallback
    return node


# ---- 비평가 X4: /clock 정지 -------------------------------------------------------------
def test_clock_stall_stops_only_in_clear() -> None:
    core = _Core(SafetyMode.CLEAR)
    node = _node(core)
    node._check_clock(ClockEvent.STALLED, 10.0)
    node._check_clock(ClockEvent.STALLED, 10.0)      # 한 번만 정지 요청
    assert len(core.stops) == 1


@pytest.mark.parametrize('mode', [SafetyMode.LEAK_RESPONSE, SafetyMode.RECOVERING])
def test_clock_stall_during_leak_response_does_not_stop(mode: SafetyMode) -> None:
    core = _Core(mode)
    node = _node(core)
    node._check_clock(ClockEvent.STALLED, 10.0)
    assert core.stops == []
    assert any(level == 'error' for level, _ in node.get_logger().lines)


# ---- 시간 되돌아감: 진행 중·수락 전 목표 모두 취소 -----------------------------------------
def test_clock_rewind_cancels_active_and_pending_goals() -> None:
    node = _node(_Core())
    handle = _Handle()
    node._goal_handles['forklift:a'] = handle
    node._pending_goals.add('facility:b')
    node._check_clock(ClockEvent.REWOUND, 1.0)
    assert handle.cancelled == 1
    assert 'facility:b' in node._cancel_on_accept


def test_clock_rewind_refused_raises_for_fault_lock() -> None:
    node = _node(_Core(rewind_ok=False))
    with pytest.raises(RuntimeError):
        node._check_clock(ClockEvent.REWOUND, 1.0)


# ---- 동료 C-2, 냉정함 N3: 고장 중 수락·결과 콜백 -------------------------------------------
def test_guarded_skips_when_faulted_unless_allowed() -> None:
    node = _node()
    calls: list[str] = []
    skipped = node._guarded('a', lambda: calls.append('a'))
    allowed = node._guarded('b', lambda: calls.append('b'), run_when_faulted=True)
    node._faulted = True
    skipped()
    allowed()
    assert calls == ['b']


def test_guarded_exception_enters_fault_and_cancels_goals() -> None:
    node = _node()
    handle = _Handle()
    node._goal_handles['forklift:a'] = handle
    node._pending_goals.add('valve:i')

    def boom() -> None:
        raise ValueError('시험')
    node._guarded('boom', boom)()
    assert node._faulted and node.fallback_calls == 1
    assert handle.cancelled == 1 and 'valve:i' in node._cancel_on_accept


def test_goal_accepted_after_fault_is_cancelled_and_core_untouched() -> None:
    node = _node()
    client = _ActionClient()
    results: list[bool] = []
    assert node._send_goal(client, 'forklift', object(), results.append, 'forklift:a')
    assert 'forklift:a' in node._pending_goals
    node._faulted = True                     # 수락 응답이 오기 전에 고장
    handle = _Handle()
    client.goal_future.value = handle
    for callback in client.goal_future.callbacks:
        callback(client.goal_future)
    assert handle.cancelled == 1             # 예전: 고장 중 콜백을 건너뛰어 목표가 계속 돎
    assert 'forklift:a' not in node._pending_goals
    for callback in handle.result_future.callbacks:
        callback(handle.result_future)
    assert results == []                     # 고장 중에는 코어에 결과를 넣지 않는다
    assert 'forklift:a' not in node._goal_handles


def test_cancel_before_accept_is_applied_on_accept() -> None:
    node = _node()
    client = _ActionClient()
    node._send_goal(client, 'facility', object(), lambda ok: None, 'facility:b')
    node._cancel('facility:b', '시험 취소')
    handle = _Handle()
    client.goal_future.value = handle
    for callback in client.goal_future.callbacks:
        callback(client.goal_future)
    assert handle.cancelled == 1


def test_rejected_goal_reports_failure_only_when_not_faulted() -> None:
    node = _node()
    client = _ActionClient()
    results: list[bool] = []
    node._send_goal(client, 'forklift', object(), results.append, 'forklift:a')
    client.goal_future.value = _Handle(accepted=False)
    for callback in client.goal_future.callbacks:
        callback(client.goal_future)
    assert results == [False]


# ---- 4차 비평가: Start 전 /clock 정지가 start를 막지 않게 ------------------------------------
def test_clock_stall_before_start_does_not_stop() -> None:
    core = _Core(SafetyMode.CLEAR, run_state=RunState.READY)
    node = _node(core)
    node._check_clock(ClockEvent.STALLED, 10.0)
    assert core.stops == []


class _Response:
    success = None
    message = ''


def test_motion_services_refused_while_clock_stalled() -> None:
    core = _Core()
    node = _node(core)
    node._ensure_core = lambda now: True
    node._clock_stalled = True
    response = node._trigger('start', 'start')(None, _Response())
    assert response.success is False and '/clock' in response.message
    response = node._trigger('emergency_stop', 'emergency_stop')(None, _Response())
    assert response.success is not False and core.calls == ['emergency_stop']


# ---- 4차 동료: 토픽과 robot_id 불일치 ----------------------------------------------------
class _RobotMsg:
    def __init__(self, robot_id: str) -> None:
        self.robot_id = robot_id


def test_robot_status_on_wrong_topic_is_ignored() -> None:
    node = _node(_Core())
    seen: list[str] = []
    node._on_robot = lambda msg: seen.append(msg.robot_id)
    handler = node._robot_handler('lift')
    handler(_RobotMsg('master'))
    handler(_RobotMsg('lift'))
    assert seen == ['lift']


# ---- 4차 동료 M17: 종료 시 수락 전 목표도 취소 예약 ------------------------------------------
def test_stop_safely_cancels_active_and_pending_goals() -> None:
    node = _node(None)                      # 코어 없음 → 대체 정지 경로
    handle = _Handle()
    node._goal_handles['forklift:a'] = handle
    node._pending_goals.add('facility:b')
    node.stop_safely()
    assert node.fallback_calls == 1 and handle.cancelled == 1
    assert 'facility:b' in node._cancel_on_accept


# ---- 4차 ROS 실측에서 발견: 같은 호출 위치의 로그 수준 변경 예외 ------------------------------
class _LeakCore:
    def __init__(self) -> None:
        self.answers = [(True, '새 유출'), (False, '종료된 사건의 중복 event_id')]

    def report_detection(self, detection, now) -> tuple[bool, str]:
        return self.answers.pop(0)


class _String:
    def __init__(self, data: str) -> None:
        self.data = data


def test_leak_event_accept_then_reject_does_not_raise_with_real_logger() -> None:
    """예전에는 info 뒤 warn을 같은 위치에서 불러 rclpy가 예외를 내 노드가 고장 잠금됐다."""
    import rclpy.logging
    node = _node(_LeakCore())
    logger = rclpy.logging.get_logger('test_leak_event_logger')
    node.get_logger = lambda: logger
    node.half_size_m = 0.3
    node.frame_id = 'map'
    text = '{"stage": "detected", "event_id": "e1", "x": 1.0, "y": 2.0}'
    node._on_leak_event(_String(text))
    node._on_leak_event(_String(text))


# ---- 5차 비평가: /clock 정지 중 reset 거절, 고장 중 상태 발행 --------------------------------
def test_reset_refused_while_clock_stalled() -> None:
    node = _node(_Core())
    node._ensure_core = lambda now: True
    node._clock_stalled = True
    response = node._trigger('reset', 'reset')(None, _Response())
    assert response.success is False and '/clock' in response.message


class _Publisher:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def test_fault_status_is_published_as_estop() -> None:
    import rclpy.clock
    node = _node(None)
    node.run_id = 'run'
    node.status_pub = _Publisher()
    clock = rclpy.clock.Clock()
    node.get_clock = lambda: clock
    node._publish_fault_status()
    msg = node.status_pub.messages[0]
    assert msg.run_state == 'FAULT' and msg.mode == msg.MODE_ESTOP
    assert msg.dispatch_allowed is False


def test_tick_while_faulted_publishes_fault_status() -> None:
    node = _node(None)
    node._faulted = True
    node._steady_now = lambda: 1.0
    published: list[str] = []

    class _Limiter:
        def ready(self, now) -> bool:
            return True
    node._fallback_limiter = _Limiter()
    node._publish_fault_status = lambda: published.append('status')
    node._tick()
    assert node.fallback_calls == 1 and published == ['status']
