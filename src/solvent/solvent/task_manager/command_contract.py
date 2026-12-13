"""중앙 제어 내부의 비동기 명령 및 결과 계약."""

from dataclasses import dataclass
from enum import auto, Enum
from math import isfinite


class CommandPhase(Enum):
    """명령 결과와 실제 정지 확인을 구분하는 단계."""

    SENT = auto()
    ACCEPTED = auto()
    SUCCEEDED = auto()
    FAILED = auto()
    STOP_REQUIRED = auto()
    STOP_UNCONFIRMED = auto()
    STOPPED = auto()


@dataclass(frozen=True)
class CommandKey:
    """실행, 작업, 단위 명령을 식별하는 내부 키."""

    run_id: str
    task_id: str
    command_id: str


class CommandTracker:
    """직렬 이벤트 처리기에서 명령 한 건의 수명과 기한을 관리한다."""

    def __init__(
        self, key: CommandKey, deadline_sec: float, stop_timeout_sec: float,
    ) -> None:
        """명령 키, 절대 마감 시각과 상대 정지 확인 기한을 초 단위로 받는다."""
        if not isfinite(deadline_sec):
            raise ValueError('명령 마감 시각은 유한해야 합니다.')
        if not isfinite(stop_timeout_sec) or stop_timeout_sec <= 0:
            raise ValueError('정지 확인 기한은 양의 유한값이어야 합니다.')
        self.key = key
        self.deadline_sec = deadline_sec
        self.stop_timeout_sec = stop_timeout_sec
        self._stop_deadline_sec = deadline_sec
        self.phase = CommandPhase.SENT

    def expire(self, now_sec: float) -> bool:
        """명령과 정지 확인의 각 기한을 적용하고 상태 변경 여부를 반환한다."""
        if not isfinite(now_sec):
            raise ValueError('현재 시각은 유한해야 합니다.')
        if (self.phase in (CommandPhase.SENT, CommandPhase.ACCEPTED)
                and now_sec >= self.deadline_sec):
            return self.require_stop(now_sec)
        if self.phase == CommandPhase.STOP_REQUIRED and now_sec >= self._stop_deadline_sec:
            self.phase = CommandPhase.STOP_UNCONFIRMED
            return True
        return False

    def require_stop(self, now_sec: float) -> bool:
        """전송 중이거나 수락된 명령을 정지 확인 대기로 전이한다."""
        if not isfinite(now_sec):
            raise ValueError('현재 시각은 유한해야 합니다.')
        if self.phase not in (CommandPhase.SENT, CommandPhase.ACCEPTED):
            return False
        self._stop_deadline_sec = now_sec + self.stop_timeout_sec
        self.phase = CommandPhase.STOP_REQUIRED
        return True

    def receive(self, key: CommandKey, phase: CommandPhase, now_sec: float) -> bool:
        """
        현재 명령의 유효한 이벤트만 반영하고 반영 여부를 반환한다.

        수락된 명령의 FAILED는 별도 정지 확인이 필요하다. 어댑터는 관측과
        현재 명령의 연관성을 확인한 뒤 SUCCEEDED 또는 STOPPED를 전달한다.
        """
        if key != self.key:
            return False
        self.expire(now_sec)
        if phase == CommandPhase.STOP_REQUIRED:
            return self.require_stop(now_sec)
        if self.phase == CommandPhase.ACCEPTED and phase == CommandPhase.FAILED:
            return self.require_stop(now_sec)
        allowed = {
            CommandPhase.SENT: (CommandPhase.ACCEPTED, CommandPhase.FAILED),
            CommandPhase.ACCEPTED: (CommandPhase.SUCCEEDED,),
            CommandPhase.STOP_REQUIRED: (CommandPhase.STOPPED,),
            CommandPhase.STOP_UNCONFIRMED: (CommandPhase.STOPPED,),
        }
        if phase not in allowed.get(self.phase, ()):
            return False
        self.phase = phase
        return True
