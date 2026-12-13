"""
안전예외 관문 (순수 Python, ROS 비의존).

정상 흐름은 배정기(NormalController)와 감독기(SafetySupervisor)가 그대로 진행한다.
이 관문은 매 주기 마지막에 한 번 점검만 하고, 정상일 때는 명령을 그대로 통과시킨다.
문제를 찾았을 때만 그 원인을 돌려주고, 코어가 정지 요청·차단·취소로 대응한다.

점검 항목 (2026-12-13 코드 평가에서 나온 구멍):
  1. 명령 종류별 허용: 정지·차단은 언제나, 정상 작업은 안전 상태가 정상일 때만 내보낸다.
     노드가 다시 보내는 명령도 같은 점검을 다시 거친다.
  2. 판단 어긋남: 배정기는 HOLD인데 감독기는 CLEAR이면 정지가 필요하다.
  3. 결과 기한: 보낸 명령의 결과가 기한 안에 오지 않으면 실패로 본다.
  4. 정지 전환: 감독기가 CLEAR를 벗어나면 진행 중인 정상 작업을, 비상정지면 모든 동작을 취소한다.
"""

from dataclasses import dataclass
from enum import auto, Enum
from math import isfinite
from typing import Mapping, Optional

from .safety_supervisor import SafetyMode


class CommandClass(Enum):
    """명령의 안전 등급. 등급마다 내보낼 수 있는 상태가 다르다."""

    SAFETY = auto()         # 정지, 공급 차단, 배관 롤백, 운영자 요청: 언제나 통과
    LEAK_RESPONSE = auto()  # 밸브 잠금 등 누출 대응 동작: 누출 대응 중에만
    WORK = auto()           # 정상 작업(지게차, 배관 연결·주입·해제): 정상 실행 중에만
    RESET = auto()          # 시설 초기화: 감독기가 CLEAR 또는 HOLD이고 리셋 중일 때만
    CANCEL = auto()         # 진행 중 동작 취소: 언제나 통과


@dataclass(frozen=True)
class GuardState:
    """점검에 쓰는 현재 상태."""

    mode: SafetyMode
    run_running: bool   # 배정기 RUNNING
    run_hold: bool      # 배정기 HOLD (명령 실패, 관측 끊김)
    resetting: bool


@dataclass
class _InFlight:
    kind: str
    command_class: CommandClass
    deadline_sec: float


class SafetyGuard:
    """명령 허용, 결과 기한, 판단 어긋남, 정지 전환 취소를 한곳에서 판단한다."""

    def __init__(self, result_timeouts_sec: Mapping[str, float]) -> None:
        """명령 종류(kind)별 결과 기한(s)을 받는다. 기한이 없는 종류는 추적하지 않는다."""
        for kind, seconds in result_timeouts_sec.items():
            if not isfinite(seconds) or seconds <= 0:
                raise ValueError(f'{kind} 결과 기한은 양의 유한값이어야 합니다: {seconds!r}')
        self._timeouts = dict(result_timeouts_sec)
        self._in_flight: dict[str, _InFlight] = {}
        self._last_mode: Optional[SafetyMode] = None

    # ---- 1. 명령 허용 ----------------------------------------------------------
    @staticmethod
    def refusal(command_class: CommandClass, state: GuardState) -> str:
        """내보내면 안 되는 이유. 내보내도 되면 빈 문자열."""
        if command_class in (CommandClass.SAFETY, CommandClass.CANCEL):
            return ''
        if command_class == CommandClass.LEAK_RESPONSE:
            return '' if state.mode == SafetyMode.LEAK_RESPONSE else (
                f'누출 대응 중이 아님({state.mode.name})')
        if command_class == CommandClass.RESET:
            if state.resetting and state.mode in (SafetyMode.CLEAR, SafetyMode.HOLD):
                return ''
            return f'리셋할 수 없는 상태({state.mode.name})'
        if state.mode != SafetyMode.CLEAR:
            return f'안전 상태 {state.mode.name}'
        if state.resetting:
            return '리셋 중'
        if not state.run_running:
            return '배정기가 실행 중이 아님'
        return ''

    # ---- 2. 판단 어긋남 -------------------------------------------------------
    @staticmethod
    def inconsistency(state: GuardState) -> str:
        """정지가 필요한 어긋남. 없으면 빈 문자열."""
        if state.run_hold and state.mode == SafetyMode.CLEAR:
            return '배정기 HOLD(명령 실패 또는 관측 끊김)인데 감독기가 CLEAR'
        return ''

    # ---- 3. 결과 기한 ----------------------------------------------------------
    def track(self, command_id: str, kind: str, command_class: CommandClass,
              now_sec: float) -> None:
        """처음 내보낸 시각부터 기한을 잰다. 다시 보내도 기한은 늘어나지 않는다."""
        timeout = self._timeouts.get(kind)
        if timeout is not None and command_id not in self._in_flight:
            self._in_flight[command_id] = _InFlight(kind, command_class, now_sec + timeout)

    def resolve(self, command_id: str) -> bool:
        """결과가 왔다. 추적 중이던 명령이면 True."""
        return self._in_flight.pop(command_id, None) is not None

    def expired(self, now_sec: float) -> tuple[tuple[str, str], ...]:
        """기한이 지난 (command_id, kind) 목록. 돌려준 명령은 추적을 끝낸다."""
        late = tuple((command_id, item.kind) for command_id, item in self._in_flight.items()
                     if now_sec >= item.deadline_sec)
        for command_id, _ in late:
            del self._in_flight[command_id]
        return late

    # ---- 4. 정지 전환 ----------------------------------------------------------
    def cancels_on_mode(self, mode: SafetyMode) -> tuple[str, ...]:
        """
        감독기 상태가 바뀐 순간 취소할 진행 중 명령.

        CLEAR를 벗어나면 정상 작업을, 비상정지로 가면 누출 대응 동작과 배관 롤백 같은
        안전 등급 동작까지 취소한다(비상정지는 모든 움직임을 멈춘다). 결과 추적 대상인
        안전 등급 명령은 배관 롤백뿐이라 공급 차단은 취소되지 않는다.
        결과가 오거나 기한이 지날 때까지 추적은 유지한다.
        """
        previous, self._last_mode = self._last_mode, mode
        if previous is None or previous == mode:
            return ()
        targets = {CommandClass.WORK} if mode != SafetyMode.CLEAR else set()
        if mode == SafetyMode.ESTOP:
            targets |= {CommandClass.LEAK_RESPONSE, CommandClass.SAFETY}
        return tuple(command_id for command_id, item in self._in_flight.items()
                     if item.command_class in targets)
