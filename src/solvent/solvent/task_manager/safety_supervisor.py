"""
중앙 안전 감독기: 비상정지, 일반 정지, 통신 단절, 누출 대응, 복구 판단 (PKG-03 Mock).

ROS 비의존 순수 모듈이다. 근거는 SYSTEM_ARCHITECTURE A05/A06, IMPLEMENTATION_TASKS T03이다.
감독기는 판단만 하고 `SafetyAction` 목록을 반환한다. 실제 정지·차단 실행은 어댑터와
로봇·시설의 로컬 안전(L0)이 맡으며, 그것을 대체하지 않는다.

핵심 규칙
- 비상정지는 어느 상태에서든 우선한다. 해제만으로 자동 재가동하지 않고 HOLD로 간다.
- 명령을 보냈다는 사실과 실제 관측을 구분한다. 차단·정지·하강·롤백·IBC 밸브 폐쇄는
  요청 시각보다 늦은 신선한 관측으로만 완료로 본다.
- 누출 시 신규 배정을 멈추고, 모든 로봇을 안전 정지시키고, A/B 공급을 모두 차단한다.
  차단이 실제로 확인되기 전에는 배관 롤백·청소를 시작하지 않는다. 격리 이후에도
  공급 정지·배관 해제가 깨지면 즉시 HOLD로 간다.
- 15초 우선순위는 모두 차단한 뒤의 배관 롤백 순서에 쓴다. 롤백은 한 번에 한 작업장씩 한다.
- 필요한 관측이 오래되면(통신 단절) HOLD로 간다. 모르는 값(None/UNKNOWN)은 안전 쪽으로 판단한다.
- 기한 초과, 재시도 소진, 지속 누출, IBC 본체 파손, 청소 3회 실패는 HOLD로 간다.
  기한이 지난 뒤 도착한 결과는 받아들이지 않는다.
- 정지 기한 안에 멈추지 않은 로봇은 비상정지로 격상한다.
- HOLD/ESTOP에서도 공급 차단 확인을 계속 추적하고, 미확인 시 재요청·경보를 낸다.
- HOLD에서는 사람 확인을 기다린다. 사건이 없으면 운영자 재개(resume_from_hold)로 CLEAR로
  돌아갈 수 있고, 사건이 있으면 사건 종료 뒤 Reset으로 새 인스턴스에서 다시 시작한다.
- DB·Frontend에 의존하지 않는다. 기록 실패가 안전 판단을 막지 않는다.
"""

from dataclasses import dataclass
from enum import auto, Enum
from math import isfinite
from typing import Callable, Optional

from .safety_policy import (
    DEFAULT_PRIORITY_WINDOW_SEC,
    MAX_CLEANING_ATTEMPTS,
    resume_plan,
    ResumePlan,
    RetryBudget,
    station_priority,
    StationPriority,
    StationUrgency,
)
from ..common.state_machine import StateMachine
from ..facility.fill_model import MAX_TANK_VOLUME_L


class SafetyMode(Enum):
    """감독기 전체 상태."""

    CLEAR = auto()          # 정상 업무 허용
    LEAK_RESPONSE = auto()  # 누출 대응 중, 신규 배정 중지
    RECOVERING = auto()     # 청결 확인 후 중앙 승인 대기
    HOLD = auto()           # 안전 정지 후 사람 확인 대기 (재개 또는 리셋)
    ESTOP = auto()          # 비상정지


class LeakPhase(Enum):
    """누출 대응 단계. FREEZE_DISPATCH와 SAFE_INTERRUPT는 감지 즉시 수행된다."""

    ISOLATING = auto()       # 공급 차단, 로봇 정지, 포크 하강, 배관 롤백 확인
    INSPECT_SOURCE = auto()  # 누출원 해결(및 IBC 밸브 폐쇄) 확인 대기
    AWAIT_TOOL = auto()      # 청소 도구 준비 대기
    CLEANING = auto()        # 청소와 CV 재확인
    DONE = auto()


class LeakCause(Enum):
    """A06 원인 분류."""

    SUPPLY_LINE = auto()  # 공급 배관/커플러
    IBC_VALVE = auto()    # IBC 하부 밸브 불완전 폐쇄
    IBC_BODY = auto()     # IBC 본체 파손/지속 유출
    TRANSPORT = auto()    # 운반 중 유출
    UNKNOWN = auto()


class CleanResult(Enum):
    """CV 재확인 결과. UNKNOWN은 CLEAN으로 처리하지 않는다."""

    CLEAN = auto()
    DIRTY = auto()
    UNKNOWN = auto()


class ActionKind(Enum):
    """어댑터에 전달할 안전 동작 종류."""

    SAFE_STOP_ROBOT = auto()       # 현재 단위 동작을 안전하게 끝내고 정지
    EMERGENCY_STOP_ROBOT = auto()  # 위험 동작 즉시 중단
    CUTOFF_SUPPLY = auto()         # 작업장 공급 차단 (메인 밸브 제외)
    LOWER_FORKS = auto()
    ROLLBACK_PIPE = auto()
    CLOSE_IBC_VALVE = auto()
    START_CLEANING = auto()
    REQUEST_OPERATOR = auto()


@dataclass(frozen=True)
class SafetyAction:
    """
    감독기가 요청한 동작.

    action_id는 `<run>/<사건 또는 system>/e<요청 세대>/<동작>/<대상>/a<시도>`이며,
    HOLD·ESTOP 진입마다 세대가 바뀌어 실행 전체에서 겹치지 않는다.
    """

    action_id: str
    kind: ActionKind
    target: str
    reason: str


@dataclass(frozen=True)
class StationObservation:
    """
    작업장 실제 상태 관측. 모르는 값은 None이다.

    supply_flowing은 명령 응답이 아니라 실제 공급 흐름 관측이다.
    volume_l은 L, remaining_fill_sec는 s, distance_to_spill_m은 m이다.
    """

    station_id: str
    supply_flowing: Optional[bool]
    pipe_connected: Optional[bool]
    volume_l: Optional[float] = None
    remaining_fill_sec: Optional[float] = None
    distance_to_spill_m: Optional[float] = None


@dataclass(frozen=True)
class RobotObservation:
    """로봇 실제 상태 관측. forks_raised는 지게차만 채운다. 모르는 값은 None."""

    robot_id: str
    stopped: Optional[bool]
    forks_raised: Optional[bool] = None


@dataclass
class _Request:
    action: Optional[SafetyAction]
    sent_sec: float
    budget: RetryBudget


_DONE = 'done'
_WAITING = 'waiting'
_TIMEOUT = 'timeout'
_OPERATOR = 'operator'


def _is_time(value: object) -> bool:
    return not isinstance(value, bool) and isinstance(value, (int, float)) and isfinite(value)


def _check_now(now_sec: object) -> None:
    # NaN 시각은 모든 기한 비교를 거짓으로 만들어 감독기를 멈추게 하므로 즉시 거부한다.
    if not _is_time(now_sec):
        raise ValueError(f'현재 시각은 유한한 숫자여야 합니다: {now_sec!r}')


class SafetySupervisor:
    """직렬 이벤트 처리기에서 호출하는 단일 실행용 안전 감독기."""

    def __init__(
        self, run_id: str, station_ids: tuple[str, ...], robot_ids: tuple[str, ...],
        forklift_id: str, now_sec: float, observation_max_age_sec: float,
        cutoff_timeout_sec: float, cutoff_max_attempts: int, step_timeout_sec: float,
        priority_window_sec: float = DEFAULT_PRIORITY_WINDOW_SEC,
        *, rollback_timeout_sec: Optional[float] = None,
        cleaning_timeout_sec: Optional[float] = None,
        stop_timeout_sec: Optional[float] = None,
        startup_grace_sec: Optional[float] = None,
        inspect_source_timeout_sec: Optional[float] = None,
        tool_ready_timeout_sec: Optional[float] = None,
        target_fill_l: float = MAX_TANK_VOLUME_L,
    ) -> None:
        """
        감시 대상과 기한을 받는다. 시각과 기한은 같은 시계의 초 단위다.

        step_timeout_sec는 로봇 정지, 포크 하강, 롤백, 누출원 확인, 도구 준비,
        청소 결과 각각의 기본 대기 기한이다. 배관 롤백과 청소는 별도 기한을 지정할 수 있다.
        stop_timeout_sec는 누출 대응 중 로봇 정지 확인 기한이다(넘으면 비상정지 격상).
        startup_grace_sec는 시작 후 모든 대상이 처음 한 번 관측될 때까지 기다리는 시간이다.
        inspect_source_timeout_sec, tool_ready_timeout_sec는 누출원 확인(밸브 폐쇄 포함)과
        청소 도구 준비 단계 기한이다. 마스터 로봇 주행이 들어가므로 따로 둔다.
        둘 다 지정하지 않으면 예전과 같이 각각 step_timeout_sec, observation_max_age_sec를 쓴다.
        target_fill_l은 복구 때 잔량을 계산하는 IBC 주입 목표량(L)이다.
        """
        _check_now(now_sec)
        self._target_fill_l = target_fill_l
        if rollback_timeout_sec is None:
            rollback_timeout_sec = step_timeout_sec
        if cleaning_timeout_sec is None:
            cleaning_timeout_sec = step_timeout_sec
        if stop_timeout_sec is None:
            stop_timeout_sec = step_timeout_sec
        if startup_grace_sec is None:
            startup_grace_sec = observation_max_age_sec
        if inspect_source_timeout_sec is None:
            inspect_source_timeout_sec = step_timeout_sec
        if tool_ready_timeout_sec is None:
            tool_ready_timeout_sec = step_timeout_sec
        for seconds in (observation_max_age_sec, cutoff_timeout_sec,
                        step_timeout_sec, priority_window_sec, rollback_timeout_sec,
                        cleaning_timeout_sec, stop_timeout_sec, startup_grace_sec,
                        inspect_source_timeout_sec, tool_ready_timeout_sec):
            if not _is_time(seconds) or seconds <= 0:
                raise ValueError('유효기간과 기한은 양의 유한값이어야 합니다.')
        if not station_ids or not robot_ids or forklift_id not in robot_ids:
            raise ValueError('작업장, 로봇 목록과 그 안의 지게차 ID가 필요합니다.')
        if len(set(station_ids)) != len(station_ids) or len(set(robot_ids)) != len(robot_ids):
            raise ValueError('작업장 또는 로봇 ID가 중복됩니다.')
        RetryBudget(cutoff_max_attempts)  # 값 검증
        self.run_id = run_id
        self.station_ids = tuple(station_ids)
        self.robot_ids = tuple(robot_ids)
        self.forklift_id = forklift_id
        self._max_age_sec = observation_max_age_sec
        self._cutoff_timeout_sec = cutoff_timeout_sec
        self._cutoff_max_attempts = cutoff_max_attempts
        self._step_timeout_sec = step_timeout_sec
        self._cleaning_timeout_sec = cleaning_timeout_sec
        self._stop_timeout_sec = stop_timeout_sec
        self._startup_grace_sec = startup_grace_sec
        self._phase_timeouts_sec = {LeakPhase.INSPECT_SOURCE: inspect_source_timeout_sec,
                                    LeakPhase.AWAIT_TOOL: tool_ready_timeout_sec,
                                    LeakPhase.CLEANING: cleaning_timeout_sec}
        self._all_seen = False
        self.rollback_timeout_sec = rollback_timeout_sec
        self._priority_window_sec = priority_window_sec
        # 아직 관측이 없는 대상은 유효기간이 지나면 단절로 판단한다. 그 전에도 배정은 막는다.
        self._created_sec = now_sec
        self._stations: dict[str, tuple[float, StationObservation]] = {}
        self._robots: dict[str, tuple[float, RobotObservation]] = {}
        self._fsm = StateMachine(SafetyMode.CLEAR, {
            SafetyMode.CLEAR: {SafetyMode.LEAK_RESPONSE, SafetyMode.ESTOP},
            SafetyMode.LEAK_RESPONSE: {SafetyMode.RECOVERING, SafetyMode.ESTOP},
            SafetyMode.RECOVERING: {SafetyMode.CLEAR, SafetyMode.ESTOP},
            # HOLD → CLEAR는 사건이 없고 정지가 확인된 뒤 운영자 재개(resume_from_hold)로만.
            SafetyMode.HOLD: {SafetyMode.ESTOP, SafetyMode.CLEAR},
            SafetyMode.ESTOP: {SafetyMode.HOLD},
        }, error_state=SafetyMode.HOLD, now_sec=now_sec)
        self.incident_id: Optional[str] = None
        self.last_incident_id: Optional[str] = None
        self.cause: Optional[LeakCause] = None
        self.leak_phase: Optional[LeakPhase] = None
        self.ignored_incidents: list[str] = []
        self.tie_unresolved = False
        self._epoch = 0
        self._requests: dict[tuple[ActionKind, str], _Request] = {}
        self._phase_deadline_sec = float('inf')
        self._connected_at_detection: set[str] = set()
        self._volume_at_cutoff_l: dict[str, Optional[float]] = {}
        self._cleaning = RetryBudget(MAX_CLEANING_ATTEMPTS)
        self._source_resolved = False
        self._ibc_valve_closed = False
        self._stop_alarm_sent = False

    # ---- 조회 ------------------------------------------------------------
    @property
    def mode(self) -> SafetyMode:
        """현재 감독기 상태."""
        return self._fsm.state

    @property
    def reason(self) -> str:
        """마지막 상태 전이 사유."""
        return self._fsm.last_reason

    def dispatch_allowed(self, now_sec: float) -> bool:
        """정상 업무 신규 배정 허용 여부. CLEAR이고 모든 대상의 관측이 신선할 때만 True."""
        _check_now(now_sec)
        return self.mode == SafetyMode.CLEAR and self._all_fresh(now_sec)

    def safety_confirmed(self, now_sec: float) -> bool:
        """모든 작업장 공급 정지와 모든 로봇 정지가 신선한 관측으로 확인되면 True."""
        _check_now(now_sec)
        return all(
            self._station_value(now_sec, station_id, 'supply_flowing') is False
            for station_id in self.station_ids
        ) and all(
            self._robot_value(now_sec, robot_id, 'stopped') is True
            for robot_id in self.robot_ids
        )

    def priority(self, now_sec: float) -> StationPriority:
        """현재 관측 기준 작업장 처리 순서. 오래된 관측은 모르는 값으로 본다."""
        return station_priority(tuple(
            StationUrgency(
                station_id,
                self._station_value(now_sec, station_id, 'remaining_fill_sec'),
                self._station_value(now_sec, station_id, 'distance_to_spill_m'),
            ) for station_id in self.station_ids
        ), self._priority_window_sec)

    # ---- 관측 입력 ---------------------------------------------------------
    def observe_station(
        self, run_id: str, observed_sec: float, observation: StationObservation,
    ) -> bool:
        """같은 실행의 더 최신 작업장 관측만 반영한다. 형식이 틀리면 거부한다."""
        if not isinstance(observation, StationObservation):
            return False
        return self._store(self._stations, self.station_ids, observation.station_id,
                           run_id, observed_sec, observation)

    def observe_robot(
        self, run_id: str, observed_sec: float, observation: RobotObservation,
    ) -> bool:
        """같은 실행의 더 최신 로봇 관측만 반영한다. 형식이 틀리면 거부한다."""
        if not isinstance(observation, RobotObservation):
            return False
        return self._store(self._robots, self.robot_ids, observation.robot_id,
                           run_id, observed_sec, observation)

    def _store(self, table: dict, known: tuple[str, ...], target: str, run_id: str,
               observed_sec: object, observation: object) -> bool:
        if run_id != self.run_id or target not in known or not _is_time(observed_sec):
            return False
        previous = table.get(target)
        if previous is not None and observed_sec <= previous[0]:
            return False
        table[target] = float(observed_sec), observation
        return True

    def _fresh(self, table: dict, now_sec: float, target: str):
        entry = table.get(target)
        if entry is None or not 0 <= now_sec - entry[0] <= self._max_age_sec:
            return None
        return entry

    def _fresh_station(self, now_sec: float, station_id: str) -> Optional[StationObservation]:
        entry = self._fresh(self._stations, now_sec, station_id)
        return entry[1] if entry else None

    def _fresh_robot(self, now_sec: float, robot_id: str) -> Optional[RobotObservation]:
        entry = self._fresh(self._robots, now_sec, robot_id)
        return entry[1] if entry else None

    def _station_value(self, now_sec: float, station_id: str, field: str) -> object:
        """신선한 관측의 필드 값. 관측이 없거나 오래되면 None(모름)."""
        observation = self._fresh_station(now_sec, station_id)
        return getattr(observation, field) if observation else None

    def _robot_value(self, now_sec: float, robot_id: str, field: str) -> object:
        """신선한 관측의 필드 값. 관측이 없거나 오래되면 None(모름)."""
        observation = self._fresh_robot(now_sec, robot_id)
        return getattr(observation, field) if observation else None

    def _all_fresh(self, now_sec: float) -> bool:
        return self._first_stale(now_sec) is None

    def _first_stale(self, now_sec: float) -> Optional[str]:
        for table, targets in ((self._stations, self.station_ids),
                               (self._robots, self.robot_ids)):
            for target in targets:
                if self._fresh(table, now_sec, target) is None:
                    return target
        return None

    def _communication_lost(self, now_sec: float) -> Optional[str]:
        stale = self._first_stale(now_sec)
        if stale is None:
            self._all_seen = True
            return None
        # 처음 모든 대상이 관측되기 전에는 시작 유예를, 그 뒤에는 관측 유효기간만 준다.
        # 시계가 생성 시각보다 뒤로 가면 유예를 주지 않는다.
        grace = self._max_age_sec if self._all_seen else self._startup_grace_sec
        if 0 <= now_sec - self._created_sec <= grace:
            return None
        return stale

    def _isolation_broken(self, now_sec: float) -> Optional[str]:
        """격리 이후 공급 정지와 배관 해제가 유지되는지 본다. 모르면 깨진 것으로 본다."""
        for station_id in self.station_ids:
            if self._station_value(now_sec, station_id, 'supply_flowing') is not False:
                return f'[station={station_id}] 공급 정지 유지 미확인'
            if self._station_value(now_sec, station_id, 'pipe_connected') is not False:
                return f'[station={station_id}] 배관 해제 유지 미확인'
        return None

    # ---- 동작 요청 공통 ------------------------------------------------------
    def _new_epoch(self) -> None:
        """이전 요청과 겹치지 않도록 요청 세대를 바꾼다."""
        self._epoch += 1
        self._requests.clear()
        self._stop_alarm_sent = False

    def _action(self, kind: ActionKind, target: str, attempt: int, reason: str) -> SafetyAction:
        scope = self.incident_id or 'system'
        return SafetyAction(
            f'{self.run_id}/{scope}/e{self._epoch}/{kind.name.lower()}/{target}/a{attempt}',
            kind, target, reason)

    def _request(self, kind: ActionKind, target: str, now_sec: float, reason: str,
                 max_attempts: int = 1) -> Optional[SafetyAction]:
        request = self._requests.get((kind, target))
        if request is None:
            request = _Request(None, now_sec, RetryBudget(max_attempts))
            self._requests[(kind, target)] = request
        attempt = request.budget.try_next()
        if attempt is None:
            return None
        request.action = self._action(kind, target, attempt, reason)
        request.sent_sec = now_sec
        return request.action

    def _confirmed_after(self, kind: ActionKind, target: str, table: dict,
                         now_sec: float, check: Callable[[object], bool]) -> bool:
        # 요청과 같은 시각의 관측은 명령 전 스냅샷일 수 있어 완료로 보지 않는다.
        request = self._requests.get((kind, target))
        entry = self._fresh(table, now_sec, target)
        return (request is not None and entry is not None
                and entry[0] > request.sent_sec and check(entry[1]))

    def _step_state(self, kind: ActionKind, target: str, table: dict, now_sec: float,
                    done: Callable[[object], bool]) -> str:
        if self._confirmed_after(kind, target, table, now_sec, done):
            return _DONE
        request = self._requests[(kind, target)]
        if kind is ActionKind.ROLLBACK_PIPE:
            timeout_sec = self.rollback_timeout_sec
        elif kind is ActionKind.SAFE_STOP_ROBOT:
            timeout_sec = self._stop_timeout_sec
        else:
            timeout_sec = self._step_timeout_sec
        return _TIMEOUT if now_sec >= request.sent_sec + timeout_sec else _WAITING

    def _stop_everything(self, now_sec: float, reason: str,
                         emergency_robots: frozenset[str]) -> list[SafetyAction]:
        """모든 로봇 정지와 모든 작업장 공급 차단을 요청한다."""
        actions = [
            self._request(
                ActionKind.EMERGENCY_STOP_ROBOT if robot_id in emergency_robots
                else ActionKind.SAFE_STOP_ROBOT, robot_id, now_sec, reason)
            for robot_id in self.robot_ids]
        actions += [self._request(ActionKind.CUTOFF_SUPPLY, station_id, now_sec, reason,
                                  self._cutoff_max_attempts)
                    for station_id in self.station_ids]
        return [action for action in actions if action is not None]

    def _hold(self, now_sec: float, reason: str,
              emergency_robots: frozenset[str] = frozenset()) -> tuple[SafetyAction, ...]:
        """HOLD로 가며 안전 정지·차단과 관리자 확인을 새 세대로 요청한다."""
        if self.mode in (SafetyMode.HOLD, SafetyMode.ESTOP):
            return ()
        self._fsm.fail(now_sec, reason)
        self.leak_phase = None
        self._new_epoch()
        actions = self._stop_everything(now_sec, reason, emergency_robots)
        actions.append(self._request(ActionKind.REQUEST_OPERATOR, _OPERATOR, now_sec, reason))
        return tuple(actions)

    def _guard(self, now_sec: float) -> Optional[tuple[SafetyAction, ...]]:
        """
        진행 전 공통 확인: 통신 단절, 격리 유지, 단계 기한.

        늦은 결과가 기한 확인보다 먼저 처리되지 않도록 tick과 모든 보고 입력이 쓴다.
        HOLD로 가면 그 동작을, 문제가 없으면 None을 반환한다.
        """
        if self.mode not in (SafetyMode.CLEAR, SafetyMode.LEAK_RESPONSE,
                             SafetyMode.RECOVERING):
            return None
        lost = self._communication_lost(now_sec)
        if lost is not None:
            return self._hold(now_sec, f'[target={lost}] 관측 단절')
        isolated = (self.mode == SafetyMode.RECOVERING or (
            self.mode == SafetyMode.LEAK_RESPONSE and self.leak_phase != LeakPhase.ISOLATING))
        if isolated:
            broken = self._isolation_broken(now_sec)
            if broken is not None:
                return self._hold(now_sec, f'[incident={self.incident_id}] {broken}')
        if (self.mode == SafetyMode.LEAK_RESPONSE and self.leak_phase != LeakPhase.ISOLATING
                and now_sec >= self._phase_deadline_sec):
            return self._hold(now_sec, f'[incident={self.incident_id}] '
                                       f'{self.leak_phase.name} 기한 초과')
        return None

    # ---- 정지 --------------------------------------------------------------
    def emergency_stop(self, now_sec: float, reason: str) -> tuple[SafetyAction, ...]:
        """어느 상태에서든 비상정지한다. 위험 동작 즉시 중단, 전체 공급 차단, 관리자 호출."""
        _check_now(now_sec)
        if self.mode == SafetyMode.ESTOP:
            return ()
        self._fsm.transition(SafetyMode.ESTOP, now_sec, reason)
        self.leak_phase = None
        self._new_epoch()
        # 포크 하강도 동작이므로 비상정지 중에는 자동으로 요청하지 않는다.
        actions = self._stop_everything(now_sec, reason, frozenset(self.robot_ids))
        actions.append(self._request(ActionKind.REQUEST_OPERATOR, _OPERATOR, now_sec, reason))
        return tuple(actions)

    def release_estop(self, now_sec: float, estop_released: bool) -> bool:
        """
        비상정지 해제를 반영한다. 자동 재가동 없이 HOLD로만 간다.

        비상정지 요청 이후의 관측으로 모든 공급 정지와 로봇 정지가 확인돼야 한다.
        """
        _check_now(now_sec)
        if self.mode != SafetyMode.ESTOP or estop_released is not True:
            return False
        stations_ok = all(self._confirmed_after(
            ActionKind.CUTOFF_SUPPLY, station_id, self._stations, now_sec,
            lambda observation: observation.supply_flowing is False)
            for station_id in self.station_ids)
        robots_ok = all(self._confirmed_after(
            ActionKind.EMERGENCY_STOP_ROBOT, robot_id, self._robots, now_sec,
            lambda observation: observation.stopped is True)
            for robot_id in self.robot_ids)
        if not (stations_ok and robots_ok):
            return False
        self._fsm.transition(SafetyMode.HOLD, now_sec, '비상정지 해제, 관리자 확인 대기')
        return True

    def resume_from_hold(self, now_sec: float, approved: bool) -> bool:
        """
        운영자 재개: HOLD에서 CLEAR로 돌아간다. 자동 재개는 없다.

        누출 사건이 없고, 모든 대상의 관측이 신선하며, 모든 공급 정지와 로봇 정지가
        확인될 때만 받는다. 누출 사건이 남아 있으면 복구 승인 경로를 써야 한다.
        """
        _check_now(now_sec)
        if (self.mode != SafetyMode.HOLD or approved is not True
                or self.incident_id is not None or not self._all_fresh(now_sec)
                or not self.safety_confirmed(now_sec)):
            return False
        self._new_epoch()
        self._fsm.transition(SafetyMode.CLEAR, now_sec, '운영자 재개')
        return True

    @property
    def valve_close_requested(self) -> bool:
        """현재 사건에서 IBC 하부 밸브 폐쇄 요청이 나갔는지."""
        return (ActionKind.CLOSE_IBC_VALVE, 'ibc') in self._requests

    @property
    def valve_requested_sec(self) -> Optional[float]:
        """현재 사건에서 IBC 하부 밸브 폐쇄를 요청한 시각(s). 요청 전이면 None."""
        request = self._requests.get((ActionKind.CLOSE_IBC_VALVE, 'ibc'))
        return None if request is None else request.sent_sec

    @property
    def cleaning_attempts(self) -> int:
        """현재 사건에서 요청한 청소 횟수. 받을 수 있는 청소 결과의 시도 번호와 같다."""
        return self._cleaning.attempts

    def confirm_valve_by_operator(self, now_sec: float, approved: bool) -> bool:
        """HOLD에서 운영자가 현장에서 IBC 하부 밸브 폐쇄를 확인했다고 반영한다."""
        _check_now(now_sec)
        if (self.mode != SafetyMode.HOLD or approved is not True or self.incident_id is None
                or self.cause != LeakCause.IBC_VALVE):
            return False
        self._ibc_valve_closed = True
        return True

    def close_incident_by_operator(self, now_sec: float, approved: bool) -> bool:
        """
        운영자 사건 종료: HOLD에서 현재 누출 사건을 닫는다. HOLD는 유지한다(자동 재가동 없음).

        비상정지 해제 뒤처럼 청소·복구 승인 경로가 끊긴 경우를 위한 것이다. 모든 공급 정지와
        로봇 정지가 신선한 관측으로 확인될 때만 받는다.
        """
        _check_now(now_sec)
        if (self.mode != SafetyMode.HOLD or approved is not True
                or not self.safety_confirmed(now_sec)
                or (self.cause == LeakCause.IBC_VALVE and not self._ibc_valve_closed)):
            return False
        if self.incident_id is not None:
            # 정지 중 감지된 사건만 닫을 때는 감독기 사건이 없다. 이전 사건 ID를 지우지 않는다.
            self.last_incident_id = self.incident_id
        self.incident_id = None
        self.cause = None
        self.leak_phase = None
        self.tie_unresolved = False
        self._source_resolved = False
        self._ibc_valve_closed = False
        return True

    def request_stop(self, now_sec: float, reason: str) -> tuple[SafetyAction, ...]:
        """일반 정지: 신규 배정 중지, 안전한 단위 동작 종료, 전체 공급 차단 후 HOLD."""
        _check_now(now_sec)
        return self._hold(now_sec, f'일반 정지: {reason}')

    def _maintain_stop(self, now_sec: float) -> tuple[SafetyAction, ...]:
        """
        HOLD/ESTOP에서 공급 차단 미확인을 재요청하고, 소진되면 한 번 경보한다.

        HOLD의 안전 정지가 stop_timeout_sec 안에 관측으로 확인되지 않은 로봇에는 비상정지를
        요청하고 운영자 경보를 한 번 보낸다(모드는 HOLD 유지). 예전에는 정지 요청을 한 번
        보내고 끝이라 로봇이 계속 움직여도 아무것도 하지 않았다.
        """
        actions = list(self._escalate_unstopped(now_sec))
        exhausted = False
        for station_id in self.station_ids:
            key = (ActionKind.CUTOFF_SUPPLY, station_id)
            request = self._requests.get(key)
            if request is None or self._confirmed_after(
                    ActionKind.CUTOFF_SUPPLY, station_id, self._stations, now_sec,
                    lambda observation: observation.supply_flowing is False):
                continue
            if now_sec < request.sent_sec + self._cutoff_timeout_sec:
                continue
            retry = self._request(ActionKind.CUTOFF_SUPPLY, station_id, now_sec,
                                  '정지 상태 공급 차단 미확인, 재요청',
                                  self._cutoff_max_attempts)
            if retry is None:
                exhausted = True
            else:
                actions.append(retry)
        if exhausted and not self._stop_alarm_sent:
            self._stop_alarm_sent = True
            actions.append(self._action(ActionKind.REQUEST_OPERATOR, 'cutoff_unconfirmed', 1,
                                        '정지 상태에서 공급 차단 확인 실패'))
        return tuple(actions)

    def _escalate_unstopped(self, now_sec: float) -> list[SafetyAction]:
        actions = []
        for robot_id in self.robot_ids:
            request = self._requests.get((ActionKind.SAFE_STOP_ROBOT, robot_id))
            if (request is None
                    or (ActionKind.EMERGENCY_STOP_ROBOT, robot_id) in self._requests
                    or now_sec < request.sent_sec + self._stop_timeout_sec
                    or self._confirmed_after(
                        ActionKind.SAFE_STOP_ROBOT, robot_id, self._robots, now_sec,
                        lambda observation: observation.stopped is True)):
                continue
            escalated = self._request(ActionKind.EMERGENCY_STOP_ROBOT, robot_id, now_sec,
                                      f'[robot={robot_id}] 정지 상태에서 로봇 정지 미확인, 비상정지 요청')
            if escalated is not None:
                actions.append(escalated)
                actions.append(self._action(
                    ActionKind.REQUEST_OPERATOR, f'robot_unstopped:{robot_id}', 1,
                    f'[robot={robot_id}] 정지 요청 {self._stop_timeout_sec:.0f}초 안에 정지 미확인'))
        return actions

    # ---- 누출 -------------------------------------------------------------
    def detect_leak(
        self, now_sec: float, incident_id: str, cause: LeakCause,
    ) -> tuple[SafetyAction, ...]:
        """
        누출 감지를 반영한다.

        대응 중 같은 사건 ID의 재감지는 무시한다(CCTV 중복). 1차 범위는 단일 유출이므로
        대응·복구 중 다른 사건이나 복구 대기 중 재감지는 HOLD로 간다. IBC 본체 파손도
        HOLD다. HOLD/ESTOP 중 감지는 기록하고 관리자에게 알린다.
        """
        _check_now(now_sec)
        if not isinstance(incident_id, str) or not incident_id:
            raise ValueError(f'사건 ID가 필요합니다: {incident_id!r}')
        if self.mode in (SafetyMode.HOLD, SafetyMode.ESTOP):
            if incident_id in self.ignored_incidents:
                return ()
            self.ignored_incidents.append(incident_id)
            actions = [self._action(ActionKind.REQUEST_OPERATOR, f'incident:{incident_id}', 1,
                                    f'[incident={incident_id}] 정지 상태 중 누출 감지')]
            if self._robot_value(now_sec, self.forklift_id, 'forks_raised') is not False:
                # 누출 대응과 같이 포크를 내린다. 들린 IBC가 유출 위에 떠 있지 않게 한다(5차 비평가 I-2).
                actions.append(self._action(
                    ActionKind.LOWER_FORKS, self.forklift_id, 1,
                    f'[incident={incident_id}] 정지 상태 중 누출 감지, 포크 하강'))
            return tuple(actions)
        if self.mode == SafetyMode.LEAK_RESPONSE and incident_id == self.incident_id:
            return ()
        if self.mode != SafetyMode.CLEAR:
            return self._hold(now_sec, f'[incident={incident_id}] 대응·복구 중 누출 감지')
        self.incident_id = incident_id
        self.cause = cause
        self._new_epoch()
        self._volume_at_cutoff_l = {}
        self._cleaning = RetryBudget(MAX_CLEANING_ATTEMPTS)
        self._source_resolved = False
        self._ibc_valve_closed = False
        self._fsm.transition(
            SafetyMode.LEAK_RESPONSE, now_sec, f'[incident={incident_id}] 누출 감지 {cause.name}')
        if cause == LeakCause.IBC_BODY:
            return self._hold(now_sec, f'[incident={incident_id}] IBC 본체 파손, 관리자 확인')
        self.leak_phase = LeakPhase.ISOLATING
        self._phase_deadline_sec = float('inf')
        # 배관 연결 여부를 모르면 연결된 것으로 본다. 복구 때 차단 시점 실제량이 필요하다.
        self._connected_at_detection = {
            station_id for station_id in self.station_ids
            if self._station_value(now_sec, station_id, 'pipe_connected') is not False
        }
        actions = self._stop_everything(
            now_sec, f'[incident={incident_id}] 누출 대응', frozenset())
        self.tie_unresolved = self.priority(now_sec).tie_unresolved
        return tuple(actions)

    def report_source(
        self, now_sec: float, incident_id: str, resolved: Optional[bool],
    ) -> tuple[SafetyAction, ...]:
        """누출원 상태 보고. 지속 누출은 복구 대기 중에도 HOLD, 모름(None)은 대기다."""
        _check_now(now_sec)
        if incident_id != self.incident_id or self.mode not in (
                SafetyMode.LEAK_RESPONSE, SafetyMode.RECOVERING):
            return ()
        if resolved is False:
            return self._hold(now_sec, f'[incident={incident_id}] 누출 지속')
        guarded = self._guard(now_sec)
        if guarded is not None:
            return guarded
        if resolved is True and self.leak_phase == LeakPhase.INSPECT_SOURCE:
            self._source_resolved = True
            self._leave_inspection_if_ready(now_sec)
        return ()

    def observe_ibc_valve(
        self, now_sec: float, incident_id: str, closed: Optional[bool],
    ) -> tuple[SafetyAction, ...]:
        """IBC 하부 밸브 폐쇄 요청 이후의 실제 관측. 폐쇄 실패는 HOLD, 모름은 대기다."""
        _check_now(now_sec)
        request = self._requests.get((ActionKind.CLOSE_IBC_VALVE, 'ibc'))
        if (incident_id != self.incident_id or request is None
                or self.leak_phase != LeakPhase.INSPECT_SOURCE or now_sec <= request.sent_sec):
            return ()
        if closed is False:
            return self._hold(now_sec, f'[incident={incident_id}] IBC 하부 밸브 폐쇄 실패')
        guarded = self._guard(now_sec)
        if guarded is not None:
            return guarded
        if closed is True:
            self._ibc_valve_closed = True
            self._leave_inspection_if_ready(now_sec)
        return ()

    @property
    def ibc_valve_closed(self) -> bool:
        """현재 사건에서 IBC 하부 밸브 폐쇄가 확인됐는지."""
        return self._ibc_valve_closed

    def _leave_inspection_if_ready(self, now_sec: float) -> None:
        if self._source_resolved and (
                self.cause != LeakCause.IBC_VALVE or self._ibc_valve_closed):
            self._enter_phase(LeakPhase.AWAIT_TOOL, now_sec)

    def report_tool_ready(self, now_sec: float, incident_id: str) -> tuple[SafetyAction, ...]:
        """청소 도구 준비 보고. 격리 유지와 기한을 확인한 뒤 첫 청소를 요청한다."""
        _check_now(now_sec)
        if incident_id != self.incident_id or self.leak_phase != LeakPhase.AWAIT_TOOL:
            return ()
        guarded = self._guard(now_sec)
        if guarded is not None:
            return guarded
        self._enter_phase(LeakPhase.CLEANING, now_sec)
        return self._next_cleaning(now_sec)

    def accepts_clean_result(self, incident_id: str, attempt: int) -> bool:
        """해당 사건·시도의 청소 결과를 지금 받을 수 있는지 반환한다(상태는 바꾸지 않음)."""
        return (incident_id == self.incident_id and self.leak_phase == LeakPhase.CLEANING
                and attempt == self._cleaning.attempts)

    def report_clean_result(
        self, now_sec: float, incident_id: str, attempt: int, result: CleanResult,
    ) -> tuple[SafetyAction, ...]:
        """현재 청소 시도의 CV 결과만 반영한다. CLEAN이 아니면 한도 안에서 재시도한다."""
        _check_now(now_sec)
        if not self.accepts_clean_result(incident_id, attempt):
            return ()
        guarded = self._guard(now_sec)
        if guarded is not None:
            return guarded
        if result == CleanResult.CLEAN:
            self.leak_phase = LeakPhase.DONE
            self._fsm.transition(
                SafetyMode.RECOVERING, now_sec, f'[incident={incident_id}] 청결 확인')
            return ()
        # 재작업 회차에는 기존 거리 조정·관측(도구 준비) 시간 예산도 허용한다.
        self._phase_deadline_sec = (now_sec + self._cleaning_timeout_sec
                                    + self._phase_timeouts_sec[LeakPhase.AWAIT_TOOL])
        return self._next_cleaning(now_sec)

    def _next_cleaning(self, now_sec: float) -> tuple[SafetyAction, ...]:
        attempt = self._cleaning.try_next()
        if attempt is None:
            return self._hold(now_sec, f'[incident={self.incident_id}] 청소 '
                                       f'{MAX_CLEANING_ATTEMPTS}회 실패')
        return (self._action(ActionKind.START_CLEANING, 'spill', attempt,
                             f'청소 {attempt}회차'),)

    def _enter_phase(self, phase: LeakPhase, now_sec: float) -> None:
        self.leak_phase = phase
        duration = self._phase_timeouts_sec.get(phase, self._step_timeout_sec)
        self._phase_deadline_sec = now_sec + duration

    # ---- 주기 처리 ----------------------------------------------------------
    def tick(self, now_sec: float) -> tuple[SafetyAction, ...]:
        """통신 단절, 격리 유지, 기한, 격리 진행, 정지 상태 차단 확인을 처리한다."""
        _check_now(now_sec)
        if self.mode in (SafetyMode.HOLD, SafetyMode.ESTOP):
            return self._maintain_stop(now_sec)
        guarded = self._guard(now_sec)
        if guarded is not None:
            return guarded
        if self.mode == SafetyMode.LEAK_RESPONSE and self.leak_phase == LeakPhase.ISOLATING:
            return self._progress_isolation(now_sec)
        return ()

    def _progress_isolation(self, now_sec: float) -> tuple[SafetyAction, ...]:
        actions: list[SafetyAction] = []
        all_cut = True
        for station_id in self.station_ids:
            if self._confirmed_after(
                    ActionKind.CUTOFF_SUPPLY, station_id, self._stations, now_sec,
                    lambda observation: observation.supply_flowing is False):
                if self._volume_at_cutoff_l.get(station_id) is None:
                    self._volume_at_cutoff_l[station_id] = \
                        self._station_value(now_sec, station_id, 'volume_l')
                continue
            all_cut = False
            request = self._requests[(ActionKind.CUTOFF_SUPPLY, station_id)]
            if now_sec >= request.sent_sec + self._cutoff_timeout_sec:
                retry = self._request(ActionKind.CUTOFF_SUPPLY, station_id, now_sec,
                                      '공급 차단 미확인, 재요청', self._cutoff_max_attempts)
                if retry is None:
                    return self._hold(now_sec, f'[station={station_id}] 공급 차단 재시도 소진')
                actions.append(retry)

        robot_states = {
            robot_id: self._step_state(
                ActionKind.SAFE_STOP_ROBOT, robot_id, self._robots, now_sec,
                lambda observation: observation.stopped is True)
            for robot_id in self.robot_ids}
        not_stopped = frozenset(
            robot_id for robot_id, state in robot_states.items() if state == _TIMEOUT)
        if not_stopped:
            return self._hold(now_sec, f'로봇 정지 미확인, 비상정지 격상: {sorted(not_stopped)}',
                              emergency_robots=not_stopped)
        robots_stopped = all(state == _DONE for state in robot_states.values())

        forks = self._progress_forks(now_sec, actions)
        pipes = self._progress_rollback(now_sec, actions) if all_cut else _WAITING
        if _TIMEOUT in (forks, pipes):
            return self._hold(
                now_sec, f'[incident={self.incident_id}] 포크 하강 또는 배관 롤백 미확인')
        if all_cut and robots_stopped and forks == _DONE and pipes == _DONE:
            self._enter_phase(LeakPhase.INSPECT_SOURCE, now_sec)
            if self.cause == LeakCause.IBC_VALVE:
                actions.append(self._request(ActionKind.CLOSE_IBC_VALVE, 'ibc', now_sec,
                                             'IBC 하부 밸브 폐쇄 요청'))
        return tuple(actions)

    def _progress_forks(self, now_sec: float, actions: list[SafetyAction]) -> str:
        """지게차 정지가 확인된 뒤에만 들린 포크를 하강시킨다."""
        if (ActionKind.LOWER_FORKS, self.forklift_id) not in self._requests:
            if not self._confirmed_after(
                    ActionKind.SAFE_STOP_ROBOT, self.forklift_id, self._robots, now_sec,
                    lambda observation: observation.stopped is True):
                return _WAITING
            if self._robot_value(now_sec, self.forklift_id, 'forks_raised') is False:
                return _DONE
            # 들림 여부를 모르면(None) 안전 쪽으로 하강을 요청하고 실제 하강 관측을 기다린다.
            actions.append(self._request(ActionKind.LOWER_FORKS, self.forklift_id, now_sec,
                                         '지게차 정지 확인, 포크 안전 하강'))
            return _WAITING
        return self._step_state(ActionKind.LOWER_FORKS, self.forklift_id, self._robots,
                                now_sec, lambda observation: observation.forks_raised is False)

    def _progress_rollback(self, now_sec: float, actions: list[SafetyAction]) -> str:
        """공급 차단이 모두 확인된 뒤, 우선순위 순서로 한 작업장씩 배관을 롤백한다."""
        for station_id in self.priority(now_sec).order:
            if (ActionKind.ROLLBACK_PIPE, station_id) in self._requests:
                state = self._step_state(
                    ActionKind.ROLLBACK_PIPE, station_id, self._stations, now_sec,
                    lambda observation: observation.pipe_connected is False)
                if state != _DONE:
                    return state
                continue
            connected = self._station_value(now_sec, station_id, 'pipe_connected')
            if connected is False:
                continue
            # 연결 여부를 모르면 롤백을 요청하고 실제 해제 관측을 기다린다.
            actions.append(self._request(ActionKind.ROLLBACK_PIPE, station_id, now_sec,
                                         '공급 차단 확인, 배관 롤백'))
            return _WAITING
        return _DONE

    # ---- 복구 --------------------------------------------------------------
    def recovery_blocker(self, now_sec: float) -> Optional[str]:
        """복구 승인을 막는 이유. 없으면 None."""
        _check_now(now_sec)
        if self.mode != SafetyMode.RECOVERING:
            return '복구 대기 상태가 아님'
        stale = self._first_stale(now_sec)
        if stale is not None:
            return f'[target={stale}] 관측 단절'
        broken = self._isolation_broken(now_sec)
        if broken is not None:
            return broken
        for robot_id in self.robot_ids:
            if self._robot_value(now_sec, robot_id, 'stopped') is not True:
                return f'[robot={robot_id}] 정지 미확인'
        if self._robot_value(now_sec, self.forklift_id, 'forks_raised') is not False:
            return '포크 하강 미확인'
        if self.cause == LeakCause.IBC_VALVE and not self._ibc_valve_closed:
            return 'IBC 하부 밸브 폐쇄 미확인'
        for station_id in self._stations_needing_plan():
            volume_l = self._volume_at_cutoff_l.get(station_id)
            if volume_l is None or not isfinite(volume_l) or volume_l < 0:
                return f'[station={station_id}] 차단 시점 실제량 미확인'
        return None

    def _stations_needing_plan(self) -> list[str]:
        # 연결돼 있었거나 일부라도 채워진 작업장은 잔량 계산이 필요하다.
        return [
            station_id for station_id in self.station_ids
            if station_id in self._connected_at_detection
            or (self._volume_at_cutoff_l.get(station_id) or 0.0) > 0.0
        ]

    def approve_recovery(
        self, now_sec: float, approved: bool,
    ) -> Optional[tuple[ResumePlan, ...]]:
        """
        중앙 승인과 실제 상태를 확인해 정상 업무로 돌아가고 재주입 계획을 반환한다.

        조건이 하나라도 맞지 않으면 None이며 상태는 그대로다(이유는 recovery_blocker).
        목표를 넘는 실제량(센서 노이즈 등)은 잔량 0으로 계산한다.
        """
        _check_now(now_sec)
        if approved is not True or self.recovery_blocker(now_sec) is not None:
            return None
        plans = tuple(
            resume_plan(station_id,
                        min(self._volume_at_cutoff_l[station_id], self._target_fill_l),
                        self._target_fill_l)
            for station_id in self._stations_needing_plan())
        self._fsm.transition(SafetyMode.CLEAR, now_sec,
                             f'[incident={self.incident_id}] 복구 승인')
        self.last_incident_id = self.incident_id
        self.incident_id = None
        self.cause = None
        self.leak_phase = None
        self.tie_unresolved = False
        return plans
