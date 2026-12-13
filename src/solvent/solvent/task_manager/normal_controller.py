"""정상 업무의 상태 전이, 작업 배정, 명령 수명을 연결한다."""

from dataclasses import dataclass
from enum import auto, Enum
from math import isfinite

from .command_contract import CommandKey, CommandPhase, CommandTracker
from .normal_scheduler import (
    propose_work,
    STATIONS,
    TankObservation,
    TankPhase,
    WorkKind,
    WorkProposal,
)
from .reservations import ReservationBook
from .world_state import WorldState
from ..common.state_machine import StateMachine


# 관측 끊김으로 HOLD에 간 경우만 운영자 재개로 RUNNING에 돌아갈 수 있다(명령 실패는 리셋).
OBSERVATION_LOST_REASON = 'IBC 관측 미확인'


class RunState(Enum):
    """정상 업무 코어에서 사용하는 실행 상태."""

    INITIALIZING = auto()
    READY = auto()
    RUNNING = auto()
    HOLD = auto()
    COMPLETED = auto()


@dataclass(frozen=True)
class Assignment:
    """어댑터에 전달할 예약된 단위 작업."""

    key: CommandKey
    work: WorkProposal


class NormalController:
    """직렬 호출로 정상 업무를 진행하고 외부 어댑터에 배정만 반환한다."""

    def __init__(
        self, world: WorldState, observation_max_age_sec: float,
        command_timeout_sec: float, stop_timeout_sec: float, *, n1_delivery_trial: bool = False,
    ) -> None:
        """세계 상태와 관측 유효기간, 명령 및 정지 확인 기한을 받는다."""
        for seconds in (observation_max_age_sec, command_timeout_sec, stop_timeout_sec):
            if not isfinite(seconds) or seconds <= 0:
                raise ValueError('유효기간과 기한은 양의 유한값이어야 합니다.')
        self.world = world
        self._observation_max_age_sec = observation_max_age_sec
        self._command_timeout_sec = command_timeout_sec
        self._stop_timeout_sec = stop_timeout_sec
        self._fsm = StateMachine(RunState.INITIALIZING, {
            RunState.INITIALIZING: {RunState.READY},
            RunState.READY: {RunState.RUNNING},
            RunState.RUNNING: {RunState.COMPLETED},
            RunState.HOLD: {RunState.RUNNING},   # recover()만 사용
        }, error_state=RunState.HOLD)
        self._reservations = ReservationBook()
        self._active: dict[CommandKey, tuple[Assignment, CommandTracker]] = {}
        self._next_id = 1
        self._preferred_station = STATIONS[0]
        self._n1_delivery_trial = n1_delivery_trial

    @property
    def state(self) -> RunState:
        """현재 실행 상태를 반환한다."""
        return self._fsm.state

    def prepare(self, now_sec: float, prerequisites_confirmed: bool) -> bool:
        """필수 준비와 초기 IBC 관측이 확인되면 READY로 전이한다."""
        if not prerequisites_confirmed or not self._fsm.can_transition(RunState.READY):
            return False
        snapshot = self.world.snapshot(now_sec, self._observation_max_age_sec)
        if snapshot is None or any(
            tank.phase != TankPhase.EMPTY or tank.location != tank.tank_id for tank in snapshot
        ):
            return False
        self._fsm.transition(RunState.READY, now_sec, '초기 상태 확인')
        return True

    def start(self, now_sec: float, start_permitted: bool) -> bool:
        """외부의 명시적인 Start 승인과 최신 관측을 확인한다."""
        if not start_permitted or self.state != RunState.READY:
            return False
        snapshot = self.world.snapshot(now_sec, self._observation_max_age_sec)
        if snapshot is None or any(
            tank.phase != TankPhase.EMPTY or tank.location != tank.tank_id for tank in snapshot
        ):
            return False
        self._fsm.transition(RunState.RUNNING, now_sec, 'Start 승인')
        return True

    def expire(self, now_sec: float) -> tuple[CommandKey, ...]:
        """기한을 확인하고 아직 정지 관측을 기다리는 명령 키를 반환한다."""
        pending_stop = []
        for key, (_, tracker) in self._active.items():
            tracker.expire(now_sec)
            if tracker.phase in (CommandPhase.STOP_REQUIRED, CommandPhase.STOP_UNCONFIRMED):
                if self.state == RunState.RUNNING:
                    self._fsm.fail(now_sec, '명령 종료 또는 정지 미확인')
                pending_stop.append(key)
        return tuple(pending_stop)

    def dispatch(
        self, now_sec: float, available_stations: frozenset[str],
        fill_start_allowed: frozenset[str], return_allowed: frozenset[str],
    ) -> tuple[Assignment, ...]:
        """실행 중 관측과 자원 예약을 확인하고 새 배정을 반환한다."""
        self.expire(now_sec)
        if self.state != RunState.RUNNING:
            return ()
        snapshot = self.world.snapshot(now_sec, self._observation_max_age_sec)
        if snapshot is None:
            self._fsm.fail(now_sec, OBSERVATION_LOST_REASON)
            return ()
        if not self._active and all(
            tank.phase == TankPhase.RETURNED and tank.location == tank.tank_id
            for tank in snapshot
        ):
            self._fsm.transition(RunState.COMPLETED, now_sec, '6기 원위치 확인')
            return ()
        if self._n1_delivery_trial:
            if self._active or not any(tank.tank_id == 'N_1' and tank.location == 'N_1'
                                       and tank.phase == TankPhase.EMPTY for tank in snapshot):
                return ()
            available_stations = available_stations & {'A'}
            fill_start_allowed = return_allowed = frozenset()
        proposals = propose_work(
            snapshot, available_stations, fill_start_allowed, return_allowed,
            frozenset(self._reservations.snapshot()), self._preferred_station,
        )
        assignments = []
        for work in proposals:
            key = CommandKey(self.world.run_id, work.tank_id, str(self._next_id))
            tracker = CommandTracker(
                key, now_sec + self._command_timeout_sec, self._stop_timeout_sec,
            )
            assignment = Assignment(key, work)
            self._reservations.claim(key.command_id, work.resources())
            self._active[key] = assignment, tracker
            self._next_id += 1
            if work.kind == WorkKind.DELIVER:
                self._preferred_station = next(
                    station for station in STATIONS if station != work.station
                )
            assignments.append(assignment)
        return tuple(assignments)

    def postpone(self, delta_sec: float) -> None:
        """
        진행 중 명령의 기한을 delta_sec만큼 늦춘다.

        정지·누출 대응으로 배정이 멈춘 동안에는 작업이 진행될 수 없으므로 그 시간을 기한에서 뺀다.
        """
        if not isfinite(delta_sec) or delta_sec <= 0:
            return
        for _, tracker in self._active.values():
            if tracker.phase in (CommandPhase.SENT, CommandPhase.ACCEPTED):
                tracker.deadline_sec += delta_sec

    def recovery_refusal(self, now_sec: float) -> str:
        """HOLD에서 RUNNING으로 돌아갈 수 없는 이유. 돌아갈 수 있으면 빈 문자열."""
        if self.state != RunState.HOLD:
            return ''
        if self._fsm.last_reason != OBSERVATION_LOST_REASON:
            return f'배정기 HOLD 원인({self._fsm.last_reason})은 리셋이 필요합니다.'
        if any(tracker.phase not in (CommandPhase.SENT, CommandPhase.ACCEPTED)
               for _, tracker in self._active.values()):
            return '실패하거나 정지 확인이 필요한 명령이 있습니다.'
        if self.world.snapshot(now_sec, self._observation_max_age_sec) is None:
            return 'IBC 관측이 아직 돌아오지 않았습니다.'
        return ''

    def recover(self, now_sec: float) -> bool:
        """관측 끊김 HOLD에서 RUNNING으로 돌아간다. 다른 원인이면 False."""
        if self.state != RunState.HOLD or self.recovery_refusal(now_sec):
            return False
        self._fsm.transition(RunState.RUNNING, now_sec, 'IBC 관측 복구, 운영자 재개')
        return True

    def receive(self, key: CommandKey, phase: CommandPhase, now_sec: float) -> bool:
        """현재 명령 이벤트를 반영하고 종료 확인된 명령의 예약을 반환한다."""
        active = self._active.get(key)
        if active is None:
            return False
        assignment, tracker = active
        if phase == CommandPhase.SUCCEEDED:
            snapshot = self.world.snapshot(now_sec, self._observation_max_age_sec)
            if snapshot is None or not self._matches_completion(assignment.work, snapshot):
                self.expire(now_sec)
                return False
        applied = tracker.receive(key, phase, now_sec)
        if tracker.phase in (
            CommandPhase.FAILED, CommandPhase.STOP_REQUIRED,
            CommandPhase.STOP_UNCONFIRMED, CommandPhase.STOPPED,
        ) and self.state == RunState.RUNNING:
            self._fsm.fail(now_sec, '명령 실패 또는 정지')
        if tracker.phase in (CommandPhase.FAILED, CommandPhase.STOPPED, CommandPhase.SUCCEEDED):
            self._reservations.release(key.command_id, assignment.work.resources())
            del self._active[key]
            if (self._n1_delivery_trial and tracker.phase == CommandPhase.SUCCEEDED
                    and self.state == RunState.RUNNING):
                self._fsm.transition(RunState.COMPLETED, now_sec, 'N_1의 A 하역과 포크 인출 확인')
        return applied

    @staticmethod
    def _matches_completion(
        work: WorkProposal, snapshot: tuple[TankObservation, ...],
    ) -> bool:
        """작업 종류별 완료 관측과 예약한 대상이 일치하는지 확인한다."""
        tank = next(tank for tank in snapshot if tank.tank_id == work.tank_id)
        if work.kind == WorkKind.DELIVER:
            return tank.location == work.station and tank.phase == TankPhase.PLACED
        if work.kind == WorkKind.FILL:
            return (
                tank.location == work.station
                and tank.phase == TankPhase.DISCONNECTED
            )
        return tank.location == tank.tank_id and tank.phase == TankPhase.RETURNED
