"""
주입(FILL) 한 건의 위 밸브 순서. ROS 없이 시험할 수 있는 상태 머신이다 (fill_valve_coordinator_node 가 쓴다).

순서: 위 밸브 열기 → 주입 → 위 밸브 잠그기 → 로봇 복귀 → 끝
  - 열기 실패: 주입하지 않는다. 결과 실패 + 매니저 정지 + 화면 알림
  - 누출 대응으로 주입이 끊기면: 로봇을 누출 대응에 넘기려고 밸브는 그대로 두고 끝낸다 (공급은 이미 차단).
    매니저가 복구 승인 뒤 같은 탱크 FILL 을 다시 보내면 열기를 건너뛰고 남은 양을 채운 뒤 잠근다
  - 잠그기 실패: 두 작업장 공급 차단 + 매니저 정지 + 화면 알림 '위 밸브 열림, 현장 확인'
  - 밸브·복귀 동작 중 누출 대응이 시작되면 로봇 동작을 취소한다 (누출 대응 노드가 로봇을 써야 한다)
"""
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import Optional


class Stage(Enum):
    """진행 단계."""

    OPENING = auto()
    FILLING = auto()
    CLOSING = auto()
    RETURNING = auto()
    DONE = auto()


class Do(Enum):
    """노드가 할 일."""

    OPEN_VALVE = auto()
    FILL = auto()
    CLOSE_VALVE = auto()
    GO_HOME = auto()
    CANCEL_ROBOT = auto()        # 진행 중인 밸브·복귀 목표 취소
    CUTOFF_ALL = auto()          # 두 작업장 공급 차단
    STOP_MANAGER = auto()        # /task_manager/stop
    NOTICE = auto()              # 화면 알림 (text)
    FINISH = auto()              # FILL 결과를 돌려준다 (success, code, text)


@dataclass(frozen=True)
class Action:
    """노드에 내리는 지시 하나."""

    do: Do
    text: str = ''
    success: bool = False
    code: str = ''


# 실패 코드 (FacilityOperation.Result.failure_code)
CODE_NOT_CLEAR = 'SAFETY_NOT_CLEAR'
CODE_OPEN_FAILED = 'TOP_VALVE_OPEN_FAILED'
CODE_CLOSE_FAILED = 'TOP_VALVE_CLOSE_FAILED'
CODE_FILL_INTERRUPTED = 'FILL_INTERRUPTED_VALVE_OPEN'
CODE_ROBOT_CANCELLED = 'ROBOT_YIELDED_TO_LEAK'


def top_valve_id(tank_id: str) -> str:
    """탱크 ID(N_1) → valves.yaml 의 위 밸브 이름(IBC_North_1_Top). 형식이 틀리면 ValueError."""
    parts = tank_id.split('_')
    if len(parts) != 2 or parts[0] not in ('N', 'S') or not parts[1].isdigit():
        raise ValueError(f'탱크 ID 형식이 틀렸습니다: {tank_id}')
    return f'IBC_{"North" if parts[0] == "N" else "South"}_{parts[1]}_Top'


@dataclass
class FillValveJob:
    """
    FILL 한 건. 결과를 받을 때마다 on_* 를 부르고, 돌려받은 Action 들을 차례로 실행한다.

    open_valves: 노드가 들고 있는 '위 밸브가 열린 채인 탱크' 집합. 이 작업이 직접 고친다.
    stop_manager_on_failure: 밸브 실패 때 매니저를 정지(HOLD)시킬지 (사용자 결정 2026-12-17: 정지).
    """

    tank_id: str
    station_id: str
    open_valves: set = field(default_factory=set)
    stop_manager_on_failure: bool = True
    stage: Optional[Stage] = None
    fill_success: bool = False
    fill_code: str = ''
    fill_text: str = ''

    def _label(self) -> str:
        return f'[tank={self.tank_id}][station={self.station_id}]'

    def _fail(self, code: str, notice: str, *, cutoff: bool = False) -> list:
        self.stage = Stage.DONE
        actions = [Action(Do.CUTOFF_ALL)] if cutoff else []
        if self.stop_manager_on_failure:
            actions.append(Action(Do.STOP_MANAGER))
        return [*actions, Action(Do.NOTICE, f'{self._label()} {notice}'),
                Action(Do.FINISH, notice, False, code)]

    def start(self, safety_clear: bool) -> list:
        """주입 요청을 받았을 때. safety_clear: 매니저가 정상(CLEAR) 상태인지."""
        if not safety_clear:
            self.stage = Stage.DONE
            return [Action(Do.FINISH, '누출 대응·정지 중이라 주입을 시작하지 않음', False, CODE_NOT_CLEAR)]
        if self.tank_id in self.open_valves:
            self.stage = Stage.FILLING
            return [Action(Do.NOTICE, f'{self._label()} 위 밸브가 열려 있어 바로 이어 주입'), Action(Do.FILL)]
        self.stage = Stage.OPENING
        return [Action(Do.OPEN_VALVE)]

    def on_open(self, success: bool, message: str) -> list:
        """위 밸브 열기 결과."""
        if self.stage != Stage.OPENING:
            return []
        if not success:
            # 손잡이가 조금 돌았을 수 있다. 공급을 시작하지 않으니 흐르지는 않는다
            return self._fail(CODE_OPEN_FAILED, f'위 밸브 열기 실패, 주입 안 함: {message}')
        self.open_valves.add(self.tank_id)
        self.stage = Stage.FILLING
        return [Action(Do.FILL)]

    def on_fill(self, success: bool, code: str, message: str, safety_clear: bool) -> list:
        """시설 주입 결과. safety_clear: 결과를 받은 지금 매니저가 정상인지."""
        if self.stage != Stage.FILLING:
            return []
        self.fill_success, self.fill_code, self.fill_text = success, code, message
        if not success and not safety_clear:
            self.stage = Stage.DONE
            notice = '누출 대응으로 주입이 멈춤. 위 밸브 열린 채 대기 (복구 뒤 이어 주입하고 잠근다)'
            return [Action(Do.NOTICE, f'{self._label()} {notice}'),
                    Action(Do.FINISH, notice, False, code or CODE_FILL_INTERRUPTED)]
        self.stage = Stage.CLOSING
        return [Action(Do.CLOSE_VALVE)]

    def on_close(self, success: bool, message: str, cancelled: bool = False) -> list:
        """위 밸브 잠그기 결과. cancelled: 누출 대응에 로봇을 넘기려고 취소했으면 True."""
        if self.stage != Stage.CLOSING:
            return []
        if success:
            self.open_valves.discard(self.tank_id)
            self.stage = Stage.RETURNING
            return [Action(Do.GO_HOME)]
        if cancelled:
            # 공급은 이미 멈췄다(주입이 끝났거나 차단됨). 누출 대응이 끝나고 매니저가 다시 보내면 잠근다
            self.stage = Stage.DONE
            notice = '누출 대응으로 위 밸브를 못 잠금. 위 밸브 열림 (복구 뒤 잠근다)'
            return [Action(Do.NOTICE, f'{self._label()} {notice}'),
                    Action(Do.FINISH, notice, False, CODE_ROBOT_CANCELLED)]
        return self._fail(CODE_CLOSE_FAILED, f'위 밸브 열림, 현장 확인 ({message})', cutoff=True)

    def on_home(self, success: bool, message: str) -> list:
        """복귀 결과. 실패해도 밸브는 잠겼으므로 주입 결과를 그대로 돌려준다."""
        if self.stage != Stage.RETURNING:
            return []
        self.stage = Stage.DONE
        actions = [] if success else [Action(Do.NOTICE, f'{self._label()} 주입 뒤 복귀 실패: {message}')]
        text = self.fill_text or ('주입 완료, 위 밸브 잠김' if self.fill_success else '주입 실패, 위 밸브 잠김')
        return [*actions, Action(Do.FINISH, text, self.fill_success, self.fill_code)]

    def on_safety_lost(self) -> list:
        """누출 대응·정지가 시작됐을 때. 로봇을 쓰는 단계면 취소한다 (결과는 on_* 로 들어온다)."""
        if self.stage in (Stage.OPENING, Stage.CLOSING, Stage.RETURNING):
            return [Action(Do.CANCEL_ROBOT)]
        return []

    def on_open_cancelled(self) -> list:
        """열기를 누출 대응 때문에 취소했을 때. 손잡이가 어디까지 돌았는지 모르므로 다음에 다시 연다."""
        if self.stage != Stage.OPENING:
            return []
        self.stage = Stage.DONE
        notice = '누출 대응으로 위 밸브 열기를 멈춤. 주입 안 함'
        return [Action(Do.NOTICE, f'{self._label()} {notice}'),
                Action(Do.FINISH, notice, False, CODE_ROBOT_CANCELLED)]
