"""
명시적 상태 머신 (AGENTS.md 7번: task_manager 처럼 순서가 있는 흐름은 플래그 대신 상태 머신으로).

ROS 없이 테스트할 수 있는 순수 클래스다. 허용한 전이만 가능하고, 바뀔 때마다 on_change 로 알린다
(노드에서는 on_change 에 info 로그·상태 토픽 발행을 연결한다).

    class TaskState(Enum):
        IDLE = 'IDLE'
        MOVING = 'MOVING'
        CLEANING = 'CLEANING'
        ERROR = 'ERROR'

    sm = StateMachine(TaskState.IDLE, {
        TaskState.IDLE: {TaskState.MOVING},
        TaskState.MOVING: {TaskState.CLEANING, TaskState.IDLE},
        TaskState.CLEANING: {TaskState.IDLE},
    }, error_state=TaskState.ERROR,
       on_change=lambda old, new, why: log.info(f'{old.name}→{new.name}: {why}'))
    sm.transition(TaskState.MOVING, now_sec, '누출 위치로 이동')
"""
from enum import Enum
from typing import Callable, Dict, Iterable, Optional


class InvalidTransition(RuntimeError):
    """허용하지 않은 상태 전이."""


class StateMachine:
    """상태 하나와 허용 전이표. 오류 상태로는 어디서든 갈 수 있다 (fail-safe)."""

    def __init__(self, initial: Enum, transitions: Dict[Enum, Iterable[Enum]],
                 error_state: Optional[Enum] = None,
                 on_change: Optional[Callable[[Enum, Enum, str], None]] = None,
                 now_sec: float = 0.0):
        """
        초기 상태와 전이표를 정한다.

        transitions: {상태: 그 상태에서 갈 수 있는 상태들}
        error_state: 어느 상태에서든 갈 수 있는 오류 상태 (안전 처리용). 오류에서 나가는 전이는 표에 적는다.
        on_change(old, new, reason): 상태가 바뀐 뒤 불린다
        now_sec: 시작 시각 (초) — 상태 경과 시간 계산용
        """
        self.state = initial
        self.transitions = {state: frozenset(targets) for state, targets in transitions.items()}
        self.error_state = error_state
        self.on_change = on_change
        self.entered_sec = float(now_sec)
        self.last_reason = 'initial'

    def can_transition(self, target: Enum) -> bool:
        """지금 상태에서 target 으로 갈 수 있는지."""
        if target == self.error_state:
            return True
        return target in self.transitions.get(self.state, frozenset())

    def transition(self, target: Enum, now_sec: float, reason: str = '') -> None:
        """
        상태를 target 으로 바꾼다. 허용하지 않은 전이면 InvalidTransition (상태는 그대로).

        같은 상태로의 전이는 표에 자기 자신을 적었을 때만 허용한다 (재진입을 실수로 놓치지 않게).
        """
        if not self.can_transition(target):
            raise InvalidTransition(
                f'{self.state.name} → {target.name} 은 허용되지 않은 전이입니다 ({reason})')
        old = self.state
        self.state = target
        self.entered_sec = float(now_sec)
        self.last_reason = reason
        if self.on_change is not None:
            self.on_change(old, target, reason)

    def fail(self, now_sec: float, reason: str) -> None:
        """오류 상태로 간다 (error_state 가 없으면 RuntimeError)."""
        if self.error_state is None:
            raise RuntimeError(f'오류 상태가 정의되지 않았습니다: {reason}')
        self.transition(self.error_state, now_sec, reason)

    def time_in_state(self, now_sec: float) -> float:
        """지금 상태에 들어온 뒤 지난 시간 (초). 상태별 타임아웃 판단에 쓴다."""
        return now_sec - self.entered_sec

    def is_in(self, *states: Enum) -> bool:
        """지금 상태가 states 중 하나인지."""
        return self.state in states


class RetryCounter:
    """
    재시도 횟수 제한 (AGENTS.md 8번: 재시도는 횟수 제한, 다 실패하면 오류 상태로).

        retry = RetryCounter(max_attempts=3)
        if retry.record_failure():   # True = 아직 재시도 가능
            다시 시도
        else:
            sm.fail(now, f'{retry.max_attempts}번 실패')
    """

    def __init__(self, max_attempts: int):
        """max_attempts: 처음 시도를 포함한 최대 시도 수 (1 이상)."""
        if max_attempts < 1:
            raise ValueError(f'max_attempts 는 1 이상이어야 합니다: {max_attempts}')
        self.max_attempts = int(max_attempts)
        self.failures = 0

    def record_failure(self) -> bool:
        """실패를 기록한다. 반환: 한 번 더 시도해도 되면 True."""
        self.failures += 1
        return self.failures < self.max_attempts

    def reset(self) -> None:
        """성공했거나 새 작업을 시작할 때 0 으로."""
        self.failures = 0

    @property
    def attempts_left(self) -> int:
        """남은 시도 수."""
        return max(self.max_attempts - self.failures, 0)
