"""
Task Manager 중앙 지휘 코어 (순수 Python, ROS 비의존).

정상 배정(NormalController), 지게차 단계(ForkliftSequence), 시설 작업, 안전 감독기,
유출 추적기를 하나로 묶는다. 입력은 관측·결과·보고이고, 출력은 장치에 보낼 명령 목록이다.
ROS 노드(task_manager_node)는 메시지를 이 코어의 입력으로 바꾸고 tick() 결과를
서비스·액션·토픽으로 내보내기만 한다. 같은 흐름을 ROS 없이 시험할 수 있다.

RESETTING: 운영자 리셋 요청 → 시설에 초기화 요청 → 요청 이후의 관측으로 초기 조건
(8기 빈 IBC 원위치, 작업장 비어 있음·공급 정지, 로봇 정지)을 확인하면 새 run_id로
부품을 새로 만들어 INITIALIZING에서 다시 시작한다. 이전 run_id의 이력은 그대로 남는다.

안전예외: 정상 흐름은 위 부품이 그대로 진행하고, 매 tick 마지막에 SafetyGuard가 점검한다.
문제가 없으면 명령을 그대로 내보내고, 문제를 찾으면 정지 요청·명령 차단·진행 동작 취소로 대응한다.
노드가 다시 보내는 명령도 screen()으로 같은 점검을 거친다.

명령을 보냈다는 사실만으로 완료로 보지 않는다. 정상 작업은 실제 IBC 관측이
완료 상태와 맞아야 끝나고, 안전 동작은 감독기가 실제 관측으로 확인한다.
"""

from dataclasses import dataclass, field, replace
from enum import Enum
from math import hypot, isfinite
from typing import Mapping, Optional, Union

from .cleaning_plan import apply_clean_verdict, approve_recovery_with_tracker
from .command_contract import CommandKey, CommandPhase
from .forklift_adapter import (
    ForkliftSequence,
    ForkliftStep,
    LIFT_ACTION,
    PreLiftCheck,
    SequenceState,
    SlotLocation,
    step_key_for,
)
from .normal_controller import Assignment, NormalController, RunState
from .normal_scheduler import STATIONS, TANK_ORDER, TankObservation, TankPhase, WorkKind
from .safety_guard import CommandClass, GuardState, SafetyGuard
from .safety_policy import ResumePlan
from .safety_supervisor import (
    ActionKind,
    LeakCause,
    LeakPhase,
    RobotObservation,
    SafetyAction,
    SafetyMode,
    SafetySupervisor,
    StationObservation,
)
from .task_config import TaskConfig
from .world_state import WorldState
from ..vision.spill_tracker import (
    AreaVerdict, Box, Detection, DUPLICATE_EVENT, SpillTracker,
)

MASTER_ROBOT_ID = 'master'
# /master/status, /lift/status 토픽의 robot_id와 같은 이름(팀 합의: master, lift)
FORKLIFT_ID = 'lift'
ROBOT_IDS = (MASTER_ROBOT_ID, FORKLIFT_ID)
STATION_SET = frozenset(STATIONS)
SAFETY_TASK_ID = 'safety'


class FacilityOp(Enum):
    """
    시설 작업 종류. 값은 FacilityOperation.action의 OP_* 상수와 같다.

    노드가 값 기준(FacilityOp(request.operation))으로 읽으므로 폐지된 작업의
    값을 다른 작업에 다시 쓰지 않는다. 2는 폐지된 ROLLBACK(자동 배관 해체)
    이며 FILL은 인터페이스 상수 값 3을 그대로 유지한다.
    """

    CONNECT = 0
    DISCONNECT = 1
    FILL = 3


class LeakReportKind(Enum):
    """유출 대응 단계 보고 종류. 값은 LeakReport.srv의 KIND_* 상수와 같다."""

    SOURCE_RESOLVED = 1
    SOURCE_ONGOING = 2
    TOOL_READY = 3
    CLEAN_RESULT = 4


@dataclass(frozen=True)
class ForkliftCommand:
    """지게차 단위 동작 요청."""

    step: ForkliftStep


@dataclass(frozen=True)
class FacilityCommand:
    """시설 작업 요청. target_l은 FILL에서만 쓴다(L)."""

    key: CommandKey
    operation: FacilityOp
    station_id: str
    tank_id: str
    target_l: float = 0.0


@dataclass(frozen=True)
class CutoffCommand:
    """작업장 공급 차단 요청. 응답은 접수일 뿐이며 정지는 관측으로 확인한다."""

    key: CommandKey
    station_id: str
    reason: str


@dataclass(frozen=True)
class SafetyRequest:
    """로봇·CV·UI로 내보낼 감독기 동작. regions는 청소 영역(map 기준, m)."""

    action: SafetyAction
    incident_id: str
    regions: tuple[Box, ...] = ()


@dataclass(frozen=True)
class CloseValveCommand:
    """IBC 하부 밸브 잠금 요청 (/amr_control/close_valve, CloseValve.action)."""

    incident_id: str
    valve_id: str
    tank_id: str


@dataclass(frozen=True)
class ResetCommand:
    """시설·시뮬레이션 초기화 요청 (/facility/reset). 응답은 접수일 뿐이며 완료는 관측으로 확인한다."""

    run_id: str
    reason: str


@dataclass(frozen=True)
class CancelCommand:
    """진행 중인 액션 목표 취소 요청. command_id는 command_id()로 만든 값이다."""

    command_id: str
    reason: str


Command = Union[ForkliftCommand, FacilityCommand, CutoffCommand, SafetyRequest,
                CloseValveCommand, ResetCommand, CancelCommand]


def _key_text(key: CommandKey) -> str:
    return f'{key.run_id}/{key.task_id}/{key.command_id}'


def command_id(command: Command) -> str:
    """결과 추적과 취소에 쓰는 명령 식별자. 결과 추적 대상이 아니면 빈 문자열."""
    if isinstance(command, ForkliftCommand):
        return f'forklift:{_key_text(command.step.step_key)}'
    if isinstance(command, FacilityCommand):
        return f'facility:{_key_text(command.key)}'
    if isinstance(command, CloseValveCommand):
        return f'valve:{command.incident_id}'
    return ''


def command_class(command: Command) -> CommandClass:
    """공급 차단·정지 요청과 정상 작업의 명령 등급을 구분한다."""
    if isinstance(command, (SafetyRequest, CutoffCommand)):
        return CommandClass.SAFETY
    if isinstance(command, CloseValveCommand):
        return CommandClass.LEAK_RESPONSE
    if isinstance(command, ResetCommand):
        return CommandClass.RESET
    if isinstance(command, CancelCommand):
        return CommandClass.CANCEL
    return CommandClass.WORK


def valve_id_for_tank(tank_id: str) -> str:
    """IBC ID(N_1, S_2)를 valves.yaml의 밸브 이름(IBC_North_1_Outlet)으로 바꾼다."""
    side = {'N': 'North', 'S': 'South'}[tank_id.split('_')[0]]
    return f'IBC_{side}_{tank_id.split("_")[1]}_Outlet'


@dataclass(frozen=True)
class StationSnapshot:
    """작업장 최신 관측. 모르는 값은 None이다."""

    stamp_sec: float
    supply_flowing: Optional[bool]
    pipe_connected: Optional[bool]
    tank_id: str
    volume_l: Optional[float]


@dataclass(frozen=True)
class CoreStatus:
    """UI·DB에 내보낼 상태 요약."""

    run_id: str
    run_state: str
    mode: SafetyMode
    leak_phase: str
    incident_id: str
    dispatch_allowed: bool
    safety_confirmed: bool
    tie_unresolved: bool
    recovery_blocker: str
    reason: str


@dataclass
class _ResetJob:
    """진행 중인 리셋. 요청 시각 이후 관측만 초기 조건 확인에 쓴다."""

    requested_sec: float
    deadline_sec: float
    tanks_ready: set[str] = field(default_factory=set)
    stations_ready: set[str] = field(default_factory=set)


@dataclass
class _ForkliftJob:
    assignment: Assignment
    sequence: ForkliftSequence
    sent_key: Optional[CommandKey] = None

    @property
    def done(self) -> bool:
        return self.sequence.state == SequenceState.COMPLETED

    @property
    def faulted(self) -> bool:
        return self.sequence.state == SequenceState.FAULT

    @property
    def awaiting(self) -> bool:
        # 성공한 단계의 키도 sent_key에 남으므로, 지금 단계를 보냈고 결과가 아직인지 본다.
        step = self.sequence.active_step
        return self.sent_key is not None and step is not None and step.step_key == self.sent_key


@dataclass
class _FillJob:
    assignment: Assignment
    operations: list[FacilityOp] = field(
        default_factory=lambda: [FacilityOp.CONNECT, FacilityOp.FILL, FacilityOp.DISCONNECT])
    index: int = 0
    attempt: int = 1
    sent_key: Optional[CommandKey] = None
    faulted: bool = False

    @property
    def done(self) -> bool:
        return self.index >= len(self.operations)

    @property
    def awaiting(self) -> bool:
        return self.sent_key is not None


class TaskManagerCore:
    """중앙 지휘 상태와 판단. 시각은 모두 같은 시계의 초 단위다."""

    def __init__(self, run_id: str, config: TaskConfig,
                 slots: Mapping[str, SlotLocation], now_sec: float,
                 frame_id: str = 'map', *, n1_delivery_trial: bool = False) -> None:
        """실행 ID, 검증된 설정, 시설 좌표와 시작 시각으로 부품을 만든다."""
        self.config = config
        self._n1_delivery_trial = n1_delivery_trial
        self.slots = slots
        self.frame_id = frame_id
        self.events: list[str] = []
        self._history_events: list[dict[str, str]] = []
        self._history_closed_incidents: set[str] = set()
        # 운영자가 바로 봐야 하는 이상. 노드는 error 로그로 남긴다.
        self.errors: list[str] = []
        self._outbox: list[Command] = []
        self._base_run_id = run_id
        self._reset_count = 0
        self._reset: Optional[_ResetJob] = None
        self._build(run_id, now_sec)

    def _build(self, run_id: str, now_sec: float) -> None:
        """한 실행(run)의 부품을 새로 만든다. 이전 실행의 관측·작업·사건은 넘기지 않는다."""
        config = self.config
        frame_id = self.frame_id
        self.run_id = run_id
        self.world = WorldState(run_id)
        self.controller = NormalController(
            self.world, config.observation_max_age_sec, config.command_timeout_sec,
            config.stop_timeout_sec, n1_delivery_trial=self._n1_delivery_trial)
        self.supervisor = SafetySupervisor(
            run_id, STATIONS, ROBOT_IDS, FORKLIFT_ID, now_sec,
            config.observation_max_age_sec, config.cutoff_timeout_sec,
            config.cutoff_max_attempts, config.step_timeout_sec, config.priority_window_sec,
            cleaning_timeout_sec=config.cleaning_timeout_sec,
            stop_timeout_sec=config.stop_timeout_sec,
            startup_grace_sec=config.startup_grace_sec,
            inspect_source_timeout_sec=config.inspect_source_timeout_sec,
            tool_ready_timeout_sec=config.tool_ready_timeout_sec,
            target_fill_l=config.target_fill_l,
            cleaning_max_attempts=2, retry_unknown_cleaning=False)
        self.tracker = SpillTracker(
            run_id, frame_id, config.spill_region_max_age_sec, config.spill_clearance_m,
            config.future_tolerance_sec, closed_event_memory_sec=config.closed_event_memory_sec)
        self.stations: dict[str, StationSnapshot] = {}
        self.jobs: dict[CommandKey, Union[_ForkliftJob, _FillJob]] = {}
        self.guard = SafetyGuard({
            'forklift': config.forklift_result_timeout_sec,
            'facility': config.facility_result_timeout_sec,
            'valve': config.valve_result_timeout_sec,
        })
        self._sent: dict[str, Command] = {}
        # 사건별 밸브 대상 IBC. 위치를 몰라 대상을 못 정하면 robot_report로 폐쇄를 인정하지 않는다.
        self._valve_targets: dict[str, str] = {}
        # 배정이 멈춘 시각. 다시 돌면 멈춘 시간만큼 진행 중 명령의 기한을 늦춘다.
        self._paused_since: Optional[float] = None
        # 운영자가 사건을 닫은 실행은 중간 상태를 믿을 수 없으므로 재개 없이 리셋만 허용한다.
        self._needs_reset = False
        # 밸브 폐쇄가 확인된 사건(로봇 보고, 밸브 액션 성공, 운영자 확인). 사건마다 따로 기억한다.
        # 감독기 플래그 하나로 보면 두 번째 사건이 첫 사건의 밸브 확인으로 닫힌다(4차 비평가 C3).
        self._valve_confirmed: set[str] = set()
        self._operator_calls = 0
        # 이번 실행에서 작업장 실제량이 0보다 컸던 IBC. 분리 뒤에는 작업장이 양을 보고하지 않아
        # (배관 해제) 밸브 대상 선택에 쓸 수 없으므로 액체가 들어간 IBC를 기억해 둔다.
        self._tanks_with_liquid: set[str] = set()

    # ---- 관측 입력 ------------------------------------------------------------
    def observe_station(self, station_id: str, stamp_sec: float,
                        supply_flowing: Optional[bool], pipe_connected: Optional[bool],
                        tank_id: str, volume_l: Optional[float],
                        remaining_fill_sec: Optional[float] = None) -> bool:
        """작업장 실제 상태를 감독기에 전달하고 최신값을 보관한다."""
        volume = volume_l if volume_l is not None and isfinite(volume_l) else None
        remaining = (remaining_fill_sec if remaining_fill_sec is not None
                     and isfinite(remaining_fill_sec) else None)
        accepted = self.supervisor.observe_station(self.run_id, stamp_sec, StationObservation(
            station_id, supply_flowing, pipe_connected, volume, remaining))
        if accepted:
            self.stations[station_id] = StationSnapshot(
                stamp_sec, supply_flowing, pipe_connected, tank_id, volume)
            if tank_id and volume is not None and volume > 0:
                self._tanks_with_liquid.add(tank_id)
            if self._reset is not None and stamp_sec > self._reset.requested_sec:
                empty = supply_flowing is False and pipe_connected is False and not tank_id
                _mark(self._reset.stations_ready, station_id, empty)
        return accepted

    def observe_tank(self, stamp_sec: float, tank: TankObservation) -> bool:
        """IBC 실제 상태를 World State에 전달한다."""
        accepted = self.world.observe_tank(self.run_id, stamp_sec, tank)
        if accepted and self._reset is not None and stamp_sec > self._reset.requested_sec:
            initial = tank.phase == TankPhase.EMPTY and tank.location == tank.tank_id
            _mark(self._reset.tanks_ready, tank.tank_id, initial)
        return accepted

    def observe_robot(self, robot_id: str, stamp_sec: float, stopped: Optional[bool],
                      forks_raised: Optional[bool] = None) -> bool:
        """로봇 실제 상태(정지 여부, 포크)를 감독기에 전달한다."""
        return self.supervisor.observe_robot(
            self.run_id, stamp_sec, RobotObservation(robot_id, stopped, forks_raised))

    # ---- 운영자 명령 ------------------------------------------------------------
    def start(self, now_sec: float) -> tuple[bool, str]:
        """명시적 Start. 8기 초기 관측과 감독기 상태가 맞아야 시작한다."""
        if self._reset is not None:
            return False, '리셋 중에는 시작할 수 없습니다.'
        if not self.supervisor.dispatch_allowed(now_sec):
            return False, f'안전 상태가 시작을 허용하지 않습니다: {self.supervisor.reason}'
        if self.controller.state == RunState.INITIALIZING:
            self.controller.prepare(now_sec, True)
        if not self.controller.start(now_sec, True):
            blocker = self._start_blocker(now_sec)
            return False, (f'시작 조건 미충족 (상태 '
                           f'{self.controller.state.name}, {blocker})')
        self.events.append(f'[run={self.run_id}] Start')
        return True, '작업을 시작했습니다.'

    def _start_blocker(self, now_sec: float) -> str:
        """Start 거부 사유를 관측으로 구체화해 알린다. 허용 판단 자체는 그대로다."""
        stale = self.world.stale_tank_ids(
            now_sec, self.config.observation_max_age_sec)
        if stale:
            return f'IBC 관측 없음: {", ".join(stale)}'
        snapshot = self.world.snapshot(
            now_sec, self.config.observation_max_age_sec)
        offenders = [
            f'{tank.tank_id}@{tank.location}({tank.phase.name})'
            for tank in snapshot or ()
            if tank.phase != TankPhase.EMPTY or tank.location != tank.tank_id
        ]
        if offenders:
            return f'초기 상태 아님: {", ".join(offenders)}'
        return 'IBC 관측 확인'

    def stop(self, now_sec: float, reason: str = '운영자 정지') -> tuple[bool, str]:
        """일반 정지. 감독기가 HOLD로 가고 공급 차단·로봇 정지를 요청한다."""
        self._queue_actions(self.supervisor.request_stop(now_sec, reason), now_sec)
        return True, f'정지 요청: {self.supervisor.mode.name}'

    def emergency_stop(self, now_sec: float, reason: str = '운영자 비상정지') -> tuple[bool, str]:
        """비상정지. 해제 후에도 자동 재개하지 않는다."""
        self._queue_actions(self.supervisor.emergency_stop(now_sec, reason), now_sec)
        return True, f'비상정지 요청: {self.supervisor.mode.name}'

    def release_estop(self, now_sec: float) -> tuple[bool, str]:
        """
        비상정지 해제 (운영자). 자동 재가동하지 않고 HOLD로만 간다.

        비상정지 이후 관측으로 모든 공급 정지와 로봇 정지가 확인돼야 한다.
        HOLD에서는 리셋으로 초기 조건부터 다시 시작한다.
        """
        if self.supervisor.mode != SafetyMode.ESTOP:
            return False, f'비상정지 상태가 아닙니다: {self.supervisor.mode.name}'
        if not self.supervisor.release_estop(now_sec, True):
            return False, '해제 불가: 비상정지 이후 공급 정지·로봇 정지가 관측되지 않았습니다.'
        self.events.append(f'[run={self.run_id}] 비상정지 해제 → HOLD')
        return True, '비상정지를 해제했습니다(HOLD).'

    def resume(self, now_sec: float) -> tuple[bool, str]:
        """
        운영자 재개: 일반 정지(HOLD) 뒤 같은 실행을 이어 간다.

        누출 사건이 없고, 배정기가 실패(HOLD)하지 않았으며, 결과를 기다리는 명령이 없고,
        공급 정지와 로봇 정지가 최신 관측으로 확인될 때만 받는다. 중단된 주입은 새 시도
        번호로 다시 보낸다(시설은 현재 양에서 목표량까지 채운다).
        """
        if self.supervisor.mode != SafetyMode.HOLD:
            return False, f'정지(HOLD) 상태가 아닙니다: {self.supervisor.mode.name}'
        if self._reset is not None:
            return False, '리셋 중입니다.'
        if self.tracker.open_incidents or self.supervisor.incident_id is not None:
            return False, '유출 사건이 남아 있습니다. 복구 승인 또는 사건 종료 후 리셋을 쓰세요.'
        if self._needs_reset:
            return False, '운영자가 사건을 닫은 실행입니다. 리셋으로 다시 시작하세요.'
        if self.controller.state == RunState.INITIALIZING:
            return False, '시작 전입니다. Start를 쓰세요.'
        controller_refusal = self.controller.recovery_refusal(now_sec)
        if controller_refusal:
            return False, f'{controller_refusal} 리셋으로 다시 시작하세요.'
        if any(job.awaiting for job in self.jobs.values()):
            return False, '결과를 기다리는 장치 명령이 있습니다.'
        if not self.supervisor.resume_from_hold(now_sec, True):
            return False, '재개 불가: 공급 정지·로봇 정지 또는 관측 신선도가 확인되지 않았습니다.'
        # 감독기를 먼저 확인한 뒤 배정기를 돌려, 둘이 어긋난 상태(관문이 다시 정지)가 생기지 않게 한다.
        self.controller.recover(now_sec)
        for job in self.jobs.values():
            if isinstance(job, _FillJob) and not job.done:
                job.attempt += 1
                job.sent_key = None
                job.faulted = False
        self.events.append(f'[run={self.run_id}] 운영자 재개')
        return True, '작업을 재개했습니다.'

    def close_incident(self, now_sec: float) -> tuple[bool, str]:
        """
        운영자 사건 종료. 비상정지 해제 뒤 HOLD에 열린 사건이 남아 재개·리셋이 모두 막힐 때 쓴다.

        운영자가 현장(누출 정지, 오염 처리)을 확인했다는 뜻이다. HOLD를 유지하고,
        이후에는 재개 없이 리셋으로만 다시 시작한다.
        """
        if self.supervisor.mode != SafetyMode.HOLD:
            return False, (f'정지(HOLD) 상태가 아닙니다: {self.supervisor.mode.name}. '
                           '누출 대응 중에는 청소·복구 승인 경로를 쓰세요.')
        if self._reset is not None:
            return False, '리셋 중입니다.'
        incidents = set(self._open_incident_ids())
        if not incidents:
            return False, '닫을 유출 사건이 없습니다.'
        unconfirmed = self._valve_unconfirmed()
        if unconfirmed:
            return False, (f'IBC 하부 밸브 폐쇄가 확인되지 않은 사건: {", ".join(unconfirmed)}. '
                           '현장에서 확인한 뒤 /task_manager/confirm_valve_closed 를 먼저 '
                           '호출하세요.')
        if not self.supervisor.close_incident_by_operator(now_sec, True):
            return False, '사건 종료 불가: 공급 정지·로봇 정지가 최신 관측으로 확인되지 않았습니다.'
        for incident_id in sorted(incidents):
            self.tracker.close_incident(incident_id, operator_confirmed=True)
        self._needs_reset = True
        self.events.append(f'[run={self.run_id}] 운영자 사건 종료: {", ".join(sorted(incidents))}'
                           ' → 리셋 필요')
        return True, '사건을 닫았습니다. 리셋으로 다시 시작하세요.'

    def _open_incident_ids(self) -> list[str]:
        """추적기와 감독기에 열린 사건 ID 전부(정렬)."""
        incidents = set(self.tracker.open_incidents)
        if self.supervisor.incident_id is not None:
            incidents.add(self.supervisor.incident_id)
        return sorted(incidents)

    def _valve_unconfirmed(self) -> list[str]:
        """
        닫기 전에 밸브 폐쇄 확인이 필요한 열린 사건.

        사건마다 본다. 감독기 사건은 원인이 IBC_VALVE일 때, 감독기 밖 사건(정지 중 감지,
        추가 유출)은 기본 원인이 IBC_VALVE일 때 확인이 필요하다(3차 X1, 4차 C3).
        """
        default_valve = self.config.default_leak_cause == LeakCause.IBC_VALVE.name
        pending = []
        for incident_id in self._open_incident_ids():
            if incident_id in self._valve_confirmed:
                continue
            if incident_id == self.supervisor.incident_id:
                if self.supervisor.cause == LeakCause.IBC_VALVE \
                        and not self.supervisor.ibc_valve_closed:
                    pending.append(incident_id)
            elif default_valve:
                pending.append(incident_id)
        return pending

    def confirm_valve_closed(self, now_sec: float) -> tuple[bool, str]:
        """운영자가 현장에서 열린 모든 사건의 IBC 하부 밸브 폐쇄를 확인했다(HOLD일 때만)."""
        incidents = set(self._open_incident_ids())
        if self.supervisor.mode != SafetyMode.HOLD or not incidents:
            return False, ('받을 수 없습니다: 정지(HOLD) 상태이고 열린 유출 사건이 있을 때만 '
                           f'씁니다(현재 {self.supervisor.mode.name}).')
        if self.supervisor.cause == LeakCause.IBC_VALVE:
            self.supervisor.confirm_valve_by_operator(now_sec, True)
        self._valve_confirmed |= incidents
        self.events.append(f'[incident={", ".join(sorted(incidents))}] 운영자 IBC 밸브 폐쇄 확인')
        return True, 'IBC 밸브 폐쇄 확인을 반영했습니다. 이제 사건을 닫을 수 있습니다.'

    def restart_after_clock_reset(self, now_sec: float) -> tuple[bool, str]:
        """
        시뮬레이션 시간이 되돌아갔을 때(Isaac Stop/Play) 새 실행으로 다시 만든다.

        되돌아간 시각에서는 모든 관측·기한이 어긋나 판단할 수 없다. 열린 유출 사건이 있으면
        기록을 지울 수 없으므로 거절한다(노드가 고장 잠금으로 처리).
        """
        if self.tracker.open_incidents or self.supervisor.incident_id is not None:
            return False, '유출 사건이 열린 채 시뮬레이션 시간이 되돌아갔습니다.'
        mode = self.supervisor.mode
        if mode == SafetyMode.ESTOP:
            # 새 실행은 CLEAR로 시작하므로 비상정지를 조용히 풀게 된다(3차 평가 X3).
            return False, '비상정지 중 시뮬레이션 시간이 되돌아갔습니다.'
        previous = self.run_id
        self._reset_count += 1
        self._reset = None
        self._build(f'{self._base_run_id}-r{self._reset_count}', now_sec)
        if mode == SafetyMode.HOLD:
            # 정지 중이었으면 새 실행도 정지로 둔다. 운영자가 리셋으로 다시 시작한다.
            self._queue_actions(self.supervisor.request_stop(
                now_sec, '정지 중 시뮬레이션 시간 되돌아감'), now_sec)
        self.events.append(f'[run={previous}] 시뮬레이션 시간 되돌아감 → 새 실행 {self.run_id} '
                           + ('(HOLD 유지, 리셋 필요)' if mode == SafetyMode.HOLD
                              else '(Start 대기)'))
        return True, self.run_id

    def approve_recovery(self, now_sec: float) -> tuple[bool, str]:
        """운영자 복구 승인. 청결 확인과 실제 상태가 맞을 때만 잔량 재주입을 시작한다."""
        carried = self._carried_tanks()
        if carried and self.supervisor.mode == SafetyMode.RECOVERING:
            # 누출 대응 중 포크를 내려 IBC가 운반 경로 중간에 놓였다. 같은 단계를 다시 보내면
            # IBC 없이 이동하거나 엉뚱한 곳에서 인양하므로 재개하지 않는다(3차 평가 4-1, X5).
            reason = f'운반 중이던 IBC {", ".join(carried)}가 경로 중간에 내려짐'
            self._queue_actions(self.supervisor.request_stop(now_sec, reason), now_sec)
            self.errors.append(f'[run={self.run_id}] 복구 거절: {reason}. 현장 정리 후 '
                               'close_incident → reset')
            return False, (f'복구 불가: {reason}. 정지(HOLD)했습니다. 현장에서 IBC를 정리한 뒤 '
                           '사건 종료(close_incident) → 리셋을 쓰세요.')
        if self.supervisor.mode == SafetyMode.RECOVERING:
            blocker = self._recovery_connection_blocker(now_sec)
            if blocker:
                return False, f'복구 불가: {blocker}'
        incident_id = self.supervisor.incident_id
        plans = approve_recovery_with_tracker(self.tracker, self.supervisor, now_sec, True)
        if plans is None:
            blocker = self.supervisor.recovery_blocker(now_sec) or '추적기 청결 미확인'
            return False, f'복구 불가: {blocker}'
        for plan in plans:
            self._resume_fill(plan, now_sec)
        self._rewind_unplugged_fills({plan.station_id for plan in plans})
        if incident_id:
            self._record_history('leak_stage', incident_id=incident_id, stage='recovery_approved')
            self._record_history('leak_finished', incident_id=incident_id, result='success')
        self.events.append(f'[run={self.run_id}] 복구 승인 '
                           + ', '.join(f'{p.station_id}:{p.remaining_l:.0f}L' for p in plans))
        return True, '복구를 승인했습니다.'

    def reset(self, now_sec: float) -> tuple[bool, str]:
        """
        운영자 리셋 요청. 같은 초기 조건으로 다시 실행하기 위해 시설 초기화를 요청한다.

        실행 중이거나 누출 대응·비상정지 중이면 거절한다. 공급 정지와 로봇 정지가
        최신 관측으로 확인되고 응답을 기다리는 장치 명령이 없을 때만 받는다.
        """
        refusal = self._reset_refusal(now_sec)
        if refusal:
            return False, f'리셋 불가: {refusal}'
        self._reset = _ResetJob(now_sec, now_sec + self.config.reset_timeout_sec)
        self._outbox.append(ResetCommand(self.run_id, '운영자 리셋'))
        self.events.append(f'[run={self.run_id}] 리셋 요청, 초기 조건 관측 대기')
        return True, '리셋을 요청했습니다.'

    def on_reset_rejected(self, now_sec: float, message: str) -> None:
        """시설이 초기화 요청을 거절했다. 상태를 모르므로 정지 상태로 둔다."""
        if self._reset is not None:
            self._fail_reset(now_sec, f'시설이 초기화를 거절: {message}')

    def _reset_refusal(self, now_sec: float) -> str:
        if self._reset is not None:
            return '이미 리셋 중입니다.'
        # 정지하면 감독기만 HOLD로 가고 배정기 상태는 RUNNING으로 남는다. 둘 다 보고 판단한다.
        if self.controller.state == RunState.RUNNING and self.supervisor.mode == SafetyMode.CLEAR:
            return '실행 중입니다. 먼저 정지하세요.'
        if self.supervisor.mode not in (SafetyMode.CLEAR, SafetyMode.HOLD):
            return f'안전 상태 {self.supervisor.mode.name}에서는 리셋할 수 없습니다.'
        if any(job.awaiting for job in self.jobs.values()):
            return '결과를 기다리는 장치 명령이 있습니다.'
        if self.tracker.open_incidents:
            # 리셋하면 사건 기록이 사라진다. 오염이 남은 채 새 실행을 허용하지 않는다.
            return '해결되지 않은 유출 사건이 있습니다: ' + ', '.join(self.tracker.open_incidents)
        if not self.supervisor.safety_confirmed(now_sec):
            return '공급 정지·로봇 정지가 최신 관측으로 확인되지 않았습니다.'
        return ''

    def _tick_reset(self, now_sec: float) -> None:
        """리셋 진행 확인. 끝나면 새 실행을 만들고, 실패하면 정지 상태로 둔다."""
        reset = self._reset
        if self.supervisor.mode not in (SafetyMode.CLEAR, SafetyMode.HOLD):
            # 누출·비상정지가 끼어들면 감독기가 이미 대응 중이다. 리셋만 그만둔다.
            self._reset = None
            self.events.append(f'[run={self.run_id}] 리셋 중단: {self.supervisor.mode.name}')
            return
        if self._open_incident_ids():
            # HOLD 중 감지는 감독기 모드를 바꾸지 않는다. 리셋을 끝내면 새 실행이 사건을 지우므로
            # 리셋을 실패시켜 정지로 둔다(4차 동료 C-1).
            self._fail_reset(now_sec, '리셋 중 유출 감지: ' + ', '.join(self._open_incident_ids()))
            return
        if (len(reset.tanks_ready) == len(TANK_ORDER)
                and reset.stations_ready == STATION_SET
                and self.supervisor.safety_confirmed(now_sec)):
            previous = self.run_id
            self._reset_count += 1
            self._reset = None
            self._build(f'{self._base_run_id}-r{self._reset_count}', now_sec)
            self.events.append(f'[run={previous}] 리셋 완료 → 새 실행 {self.run_id}')
        elif now_sec >= reset.deadline_sec:
            self._fail_reset(
                now_sec, f'{self.config.reset_timeout_sec:.0f}초 안에 초기 조건 미확인'
                + self._reset_blocker(reset))

    @staticmethod
    def _reset_blocker(reset: _ResetJob) -> str:
        """리셋 기한 초과 때 아직 확인 안 된 IBC와 작업장을 알림 문구에 덧붙인다."""
        tanks = sorted(set(TANK_ORDER) - reset.tanks_ready)
        stations = sorted(STATION_SET - reset.stations_ready)
        parts = []
        if tanks:
            parts.append('IBC: ' + ', '.join(tanks))
        if stations:
            parts.append('작업장: ' + ', '.join(stations))
        return f' ({", ".join(parts)})' if parts else ''

    def _fail_reset(self, now_sec: float, reason: str) -> None:
        self._reset = None
        self.events.append(f'[run={self.run_id}] 리셋 실패: {reason}')
        self._queue_actions(self.supervisor.request_stop(now_sec, f'리셋 실패: {reason}'),
                            now_sec)

    # ---- 유출 입력 --------------------------------------------------------------
    def report_detection(self, detection: Detection, now_sec: float) -> tuple[bool, str]:
        """CV 감지 한 건. 새 사건이면 감독기에 누출 대응을 시작시킨다."""
        result = self.tracker.report_detection(detection, now_sec)
        if not result.accepted or result.incident_id is None:
            return False, result.reason
        if result.is_new:
            self._record_history('leak_detected', incident_id=result.incident_id,
                                 zone=detection.zone or 'unknown')
            # CV는 원인을 모르므로 설정의 기본 원인으로 시작하고, 누출원 보고로 판단한다.
            self.events.append(f'[incident={result.incident_id}] 유출 감지 {detection.camera_id}')
            self._queue_actions(self.supervisor.detect_leak(
                now_sec, result.incident_id, LeakCause[self.config.default_leak_cause]), now_sec)
        elif (self.supervisor.mode == SafetyMode.RECOVERING
              and result.incident_id == self.supervisor.incident_id
              and result.reason != DUPLICATE_EVENT):
            # 이미 반영한 event_id의 재발행은 재감지가 아니다(4차 비평가 C2).
            # 청결 확인 뒤 같은 자리에서 다시 보이면 추적기는 청결 확인을 지우는데 감독기는
            # 청소 단계를 이미 끝내, 복구 승인도 청소도 못 하는 교착이 된다(3차 평가 X2).
            reason = f'[incident={result.incident_id}] 청결 확인 뒤 유출 재감지'
            self.errors.append(f'{reason}. 정지합니다. 현장 확인 후 close_incident → reset')
            self._queue_actions(self.supervisor.request_stop(now_sec, reason), now_sec)
        return True, result.reason

    def report_leak_step(self, now_sec: float, kind: LeakReportKind, incident_id: str,
                         attempt: int = 0, verdict: AreaVerdict = AreaVerdict.UNKNOWN,
                         stamp_sec: Optional[float] = None, frame_id: Optional[str] = None,
                         remaining: tuple[Box, ...] = ()) -> tuple[bool, str]:
        """로봇·CV·운영자의 유출 대응 단계 보고를 반영한다."""
        if incident_id != self.supervisor.incident_id:
            if incident_id and incident_id == self.supervisor.last_incident_id:
                if kind == LeakReportKind.SOURCE_ONGOING:
                    # 끝난 사건에서 누출이 계속된다는 보고는 버리지 않는다(4차 냉정함 I2).
                    reason = f'[incident={incident_id}] 종료된 사건의 누출 지속 보고'
                    self.errors.append(f'{reason} → 정지')
                    self._queue_actions(self.supervisor.request_stop(now_sec, reason), now_sec)
                    return True, f'{reason}: 정지했습니다.'
                # 이미 끝난 사건의 재전송. 거절하면 보낸 쪽이 계속 다시 보낸다.
                return True, f'이미 종료된 사건입니다: {incident_id}'
            return False, f'현재 사건이 아닙니다: {incident_id}'
        if self._already_applied(kind, attempt):
            return True, f'이미 반영됨: {kind.name}'
        if (self.supervisor.mode in (SafetyMode.HOLD, SafetyMode.ESTOP)
                and kind == LeakReportKind.SOURCE_ONGOING):
            # 이미 정지했으므로 더 멈출 것은 없다. 운영자가 바로 알도록 부른다(5차 동료 I-1).
            reason = f'[incident={incident_id}] 정지 중 누출 지속 보고'
            self.errors.append(f'{reason}. 운영자 현장 확인 필요')
            self._request_operator(f'source_ongoing:{incident_id}', reason)
            return True, f'{reason}: 운영자를 호출했습니다. 다시 보내지 마세요.'
        if self.supervisor.mode in (SafetyMode.HOLD, SafetyMode.ESTOP):
            # 정지 중에는 유출 대응 단계가 다시 오지 않는다. 거절(accepted=False)로 답하면 보낸
            # 쪽이 계약대로 끝없이 다시 보내므로, 받았지만 반영하지 않았다고 답한다(4차 동료 I-1).
            return True, (f'정지 상태({self.supervisor.mode.name})라 반영하지 않았습니다. '
                          '다시 보내지 마세요(운영자 조치 대기).')
        refusal = self._report_refusal(kind, now_sec)
        if refusal:
            return False, refusal
        if kind == LeakReportKind.SOURCE_RESOLVED:
            actions = self.supervisor.report_source(now_sec, incident_id, True)
        elif kind == LeakReportKind.SOURCE_ONGOING:
            actions = self.supervisor.report_source(now_sec, incident_id, False)
        elif kind == LeakReportKind.TOOL_READY:
            actions = self.supervisor.report_tool_ready(now_sec, incident_id)
        else:
            actions = apply_clean_verdict(
                self.tracker, self.supervisor, now_sec, incident_id, attempt,
                frame_id or self.frame_id, now_sec if stamp_sec is None else stamp_sec,
                verdict, remaining)
            if actions is None:
                return False, self._clean_refusal(attempt, frame_id, stamp_sec, now_sec)
            self.events.append(f'[incident={incident_id}] 청소 {attempt}회차 {verdict.name}')
            self._record_history('leak_stage', incident_id=incident_id,
                                 stage=f'clean_{attempt}_{verdict.name.lower()}')
        self._queue_actions(actions, now_sec)
        return True, f'반영됨: {self.supervisor.mode.name}'

    # ---- 장치 결과 입력 ----------------------------------------------------------
    def on_forklift_result(self, step_key: CommandKey, success: bool, now_sec: float) -> bool:
        """지게차 단계 결과. 유출 대응 중 실패는 중단으로 보고 복구 후 같은 단계를 다시 보낸다."""
        self.guard.resolve(f'forklift:{_key_text(step_key)}')
        for job in self.jobs.values():
            if isinstance(job, _ForkliftJob) and job.sent_key == step_key:
                if success:
                    return job.sequence.report(step_key, CommandPhase.SUCCEEDED, now_sec)
                job.sent_key = None
                if self.supervisor.mode == SafetyMode.CLEAR:
                    return job.sequence.report(step_key, CommandPhase.FAILED, now_sec)
                return True
        return False

    def _report_refusal(self, kind: LeakReportKind, now_sec: float) -> str:
        """
        지금 단계에서 받을 수 없는 보고면 그 이유. 받지 않은 보고는 accepted=False로 돌려준다.

        예전에는 단계가 안 맞아도 '반영됨'이라 답하고 버려서, 보낸 쪽이 다시 보내지 않았다.
        누출 지속(SOURCE_ONGOING)은 정지로 이어지므로 단계와 관계없이 받는다.
        """
        phase = self.supervisor.leak_phase
        phase_name = phase.name if phase else '없음'
        if kind == LeakReportKind.SOURCE_RESOLVED:
            if phase != LeakPhase.INSPECT_SOURCE:
                return f'누출원 확인 단계가 아닙니다({phase_name}). 그 단계에서 다시 보고하세요.'
            if self._valve_by_report():
                return self._accept_valve_report(now_sec)
        if kind == LeakReportKind.TOOL_READY and phase != LeakPhase.AWAIT_TOOL:
            return f'청소 도구 준비 단계가 아닙니다({phase_name}).'
        return ''

    def _request_operator(self, target: str, reason: str) -> None:
        """감독기를 거치지 않는 운영자 호출. action_id는 실행 안에서 고유하다."""
        self._operator_calls += 1
        action_id = f'{self.run_id}/core/request_operator/{target}/n{self._operator_calls}'
        action = SafetyAction(action_id, ActionKind.REQUEST_OPERATOR, target, reason)
        self._outbox.append(SafetyRequest(action, self.supervisor.incident_id or ''))
        self.events.append(f'[action={action.action_id}] {reason}')

    def _already_applied(self, kind: LeakReportKind, attempt: int) -> bool:
        """
        이미 지나간 단계의 보고인지(재전송). 이런 보고는 accepted=True로 답해 재전송을 멈춘다.

        3차 평가 C-3: 예전에는 거절(accepted=False)로 답해, 거절되면 다시 보내라는 약속을
        따르는 쪽이 끝없이 다시 보냈다.
        """
        phase = self.supervisor.leak_phase
        if phase is None:
            return False
        order = [LeakPhase.ISOLATING, LeakPhase.INSPECT_SOURCE, LeakPhase.AWAIT_TOOL,
                 LeakPhase.CLEANING, LeakPhase.DONE]
        position = order.index(phase) if phase in order else -1
        if kind == LeakReportKind.SOURCE_RESOLVED:
            return position > order.index(LeakPhase.INSPECT_SOURCE)
        if kind == LeakReportKind.TOOL_READY:
            return position > order.index(LeakPhase.AWAIT_TOOL)
        if kind == LeakReportKind.CLEAN_RESULT:
            attempts = self.supervisor.cleaning_attempts
            return 0 < attempt < attempts or (phase == LeakPhase.DONE and 0 < attempt <= attempts)
        return False

    def _clean_refusal(self, attempt: int, frame_id: Optional[str], stamp_sec: Optional[float],
                       now_sec: float) -> str:
        """청소 결과를 받지 못한 구체적인 이유(보낸 쪽이 무엇을 고쳐야 하는지)."""
        phase = self.supervisor.leak_phase
        if phase != LeakPhase.CLEANING:
            return f'청소 단계가 아닙니다({phase.name if phase else "없음"}).'
        expected = self.supervisor.cleaning_attempts
        if attempt != expected:
            return f'청소 시도 번호가 다릅니다: 받은 {attempt}, 기대 {expected}.'
        if frame_id and frame_id != self.frame_id:
            return f'좌표계가 다릅니다: 받은 {frame_id}, 기대 {self.frame_id}.'
        if stamp_sec is not None and stamp_sec > now_sec + self.config.future_tolerance_sec:
            return f'미래 시각의 결과입니다: stamp {stamp_sec:.3f} > 현재 {now_sec:.3f}.'
        return '청소 결과를 받을 수 없습니다(영역 형식 또는 시각 확인).'

    def _valve_by_report(self) -> bool:
        return (self.config.valve_close_by == 'robot_report'
                and self.supervisor.cause == LeakCause.IBC_VALVE
                and not self.supervisor.ibc_valve_closed)

    def _accept_valve_report(self, now_sec: float) -> str:
        """
        1차 robot_report: 로봇의 누출원 해결 보고를 밸브 폐쇄로 본다.

        밸브 요청 후 valve_report_min_delay_sec이 지난 보고만 받는다. 요청 전이거나 대상 IBC를
        모르면 받지 않는다. IBC 범위에 들어가 밸브를 닫은 뒤 보고하는 것은 로봇 쪽 약속이다
        (TM은 로봇 위치를 확인하지 않는다).
        """
        incident = self.supervisor.incident_id or ''
        if not self.supervisor.valve_close_requested:
            return 'IBC 밸브 폐쇄 요청 전입니다. 요청(safety_actions kind 6)을 받은 뒤 보고하세요.'
        if incident not in self._valve_targets:
            return 'IBC 밸브 대상(IBC 위치)을 모릅니다. 운영자 확인이 필요합니다.'
        requested = self.supervisor.valve_requested_sec
        min_delay = self.config.valve_report_min_delay_sec
        if requested is None or now_sec - requested < min_delay:
            # 요청을 받고 IBC까지 가서 닫기에는 너무 이른 보고. 이전 보고의 재전송일 수 있다.
            return (f'밸브 폐쇄 요청 후 {min_delay:.1f}초가 지나지 않았습니다. '
                    'IBC에서 밸브를 닫은 뒤 다시 보고하세요.')
        self._queue_actions(self.supervisor.observe_ibc_valve(now_sec, incident, True), now_sec)
        if self.supervisor.mode != SafetyMode.LEAK_RESPONSE:
            return f'반영하지 못했습니다: 안전 상태 {self.supervisor.mode.name}.'
        if not self.supervisor.ibc_valve_closed:
            return '밸브 폐쇄를 반영하지 못했습니다(관측 단절 또는 격리 이상). 다시 보고하세요.'
        self._valve_confirmed.add(incident)
        self.events.append(f'[incident={incident}][tank={self._valve_targets[incident]}] '
                           '로봇 보고로 IBC 밸브 폐쇄 확인')
        return ''

    def on_close_valve_result(self, incident_id: str, success: bool,
                              now_sec: float) -> bool:
        """
        밸브 잠금 결과. 담당 노드는 밸브 각도를 확인한 경우에만 성공을 보고한다.

        성공은 잠김 관측, 실패는 잠김 실패(HOLD)로 감독기에 전달한다.
        """
        self.guard.resolve(f'valve:{incident_id}')
        if incident_id != self.supervisor.incident_id:
            return False
        self._queue_actions(self.supervisor.observe_ibc_valve(now_sec, incident_id, success),
                            now_sec)
        if self.supervisor.ibc_valve_closed:
            self._valve_confirmed.add(incident_id)
        elif not success:
            self._valve_confirmed.discard(incident_id)
        return True

    def on_facility_result(self, key: CommandKey, success: bool, now_sec: float) -> bool:
        """시설 작업 결과. 유출 대응 중 중단된 주입은 복구 승인 때 다시 시작한다."""
        self.guard.resolve(f'facility:{_key_text(key)}')
        for job in self.jobs.values():
            if isinstance(job, _FillJob) and job.sent_key == key:
                job.sent_key = None
                if success:
                    job.index += 1
                elif self.supervisor.mode == SafetyMode.CLEAR:
                    job.faulted = True
                return True
        return False

    # ---- 주기 처리 --------------------------------------------------------------
    def tick(self, now_sec: float) -> list[Command]:
        """감독기 확인 → 새 배정 → 작업 진행 → 완료 판정 순서로 처리하고 명령을 돌려준다."""
        self._queue_actions(self.supervisor.tick(now_sec), now_sec)
        if self._reset is not None:
            self._tick_reset(now_sec)
        else:
            allowed = self.supervisor.dispatch_allowed(now_sec)
            self._track_pause(now_sec, allowed and self.controller.state == RunState.RUNNING)
            if allowed and self.controller.state == RunState.RUNNING:
                for assignment in self.controller.dispatch(
                        now_sec, STATION_SET, STATION_SET, STATION_SET):
                    self._start_job(assignment, now_sec)
            for job in list(self.jobs.values()):
                if allowed:
                    self._advance(job, now_sec)
            self._finish_jobs(now_sec)
        self._guard_check(now_sec)
        commands, self._outbox = self._outbox, []
        return self.screen(commands, now_sec)

    def _track_pause(self, now_sec: float, dispatching: bool) -> None:
        """배정이 멈춘 시간만큼 진행 중 명령의 기한을 늦춘다(정지 뒤 재개 시 가짜 기한 초과 방지)."""
        if not dispatching:
            if self._paused_since is None:
                self._paused_since = now_sec
            return
        if self._paused_since is not None:
            self.controller.postpone(now_sec - self._paused_since)
            self._paused_since = None

    # ---- 안전예외 ---------------------------------------------------------------
    def screen(self, commands: list[Command], now_sec: float) -> list[Command]:
        """
        내보낼 명령을 안전 관문에 통과시킨다. 노드가 다시 보내는 명령도 이것을 거친다.

        막힌 정상 작업은 보낸 적 없는 것으로 되돌려, 안전해지면 코어가 다시 만든다.
        """
        state = self._guard_state()
        passed = []
        for command in commands:
            refusal = self.guard.refusal(command_class(command), state)
            if refusal:
                self._unsend(command)
                self.events.append(f'[guard] 차단 {type(command).__name__}: {refusal}')
                continue
            identifier = command_id(command)
            if identifier:
                self.guard.track(identifier, identifier.split(':', 1)[0],
                                 command_class(command), now_sec)
                self._sent[identifier] = command
            passed.append(command)
        return passed

    def _guard_state(self) -> GuardState:
        return GuardState(self.supervisor.mode, self.controller.state == RunState.RUNNING,
                          self.controller.state == RunState.HOLD, self._reset is not None)

    def _guard_check(self, now_sec: float) -> None:
        """판단 어긋남, 결과 기한 초과, 정지 전환을 점검하고 대응을 큐에 넣는다."""
        for identifier, kind in self.guard.expired(now_sec):
            command = self._sent.pop(identifier, None)
            self._outbox.append(CancelCommand(identifier, f'{kind} 결과 기한 초과'))
            if command is not None:
                self._fail_result(command, now_sec)
            self._safety_stop(now_sec, f'{kind} 결과 기한 초과({identifier})')
        reason = self.guard.inconsistency(self._guard_state())
        if reason:
            self._safety_stop(now_sec, reason)
        for identifier in self.guard.cancels_on_mode(self.supervisor.mode):
            self._outbox.append(CancelCommand(
                identifier, f'안전 상태 {self.supervisor.mode.name} 전환'))

    def _safety_stop(self, now_sec: float, reason: str) -> None:
        self.events.append(f'[guard] 안전예외: {reason} → 정지 요청')
        if self.supervisor.mode in (SafetyMode.CLEAR, SafetyMode.RECOVERING):
            self._queue_actions(self.supervisor.request_stop(now_sec, f'안전예외: {reason}'),
                                now_sec)

    def _fail_result(self, command: Command, now_sec: float) -> None:
        """결과가 오지 않은 명령을 실패로 처리한다. 늦게 온 결과는 짝이 없어 무시된다."""
        if isinstance(command, ForkliftCommand):
            self.on_forklift_result(command.step.step_key, False, now_sec)
        elif isinstance(command, FacilityCommand):
            self.on_facility_result(command.key, False, now_sec)
        elif isinstance(command, CloseValveCommand):
            self.on_close_valve_result(command.incident_id, False, now_sec)

    def _unsend(self, command: Command) -> None:
        """
        막힌 정상 작업을 보내지 않은 것으로 되돌린다.

        결과 기한 추적도 지운다. 남겨 두면 나중에 같은 명령을 새로 보낼 때 처음 기한이 그대로 쓰여
        가짜 기한 초과가 난다(2차 평가 A).
        """
        identifier = command_id(command)
        if identifier:
            self.guard.resolve(identifier)
            self._sent.pop(identifier, None)
        for job in self.jobs.values():
            if isinstance(command, ForkliftCommand) and isinstance(job, _ForkliftJob) \
                    and job.sent_key == command.step.step_key:
                job.sent_key = None
            elif isinstance(command, FacilityCommand) and isinstance(job, _FillJob) \
                    and job.sent_key == command.key:
                job.sent_key = None

    def _recovery_blocker(self, now_sec: float) -> str:
        """상태 토픽에 보일 복구 차단 이유. 운반 중 내려놓은 IBC도 보여 준다(5차 동료 I-4)."""
        carried = self._carried_tanks()
        if carried:
            return f'운반 중이던 IBC {", ".join(carried)}가 경로 중간에 내려짐(사건 종료 후 리셋)'
        return (self.supervisor.recovery_blocker(now_sec)
                or self._recovery_connection_blocker(now_sec))

    def _recovery_connection_blocker(self, now_sec: float) -> str:
        """복구할 주입 작업과 최신 배관 관측의 대상이 일치하는지 확인한다."""
        for job in self.jobs.values():
            if not isinstance(job, _FillJob) or job.done:
                continue
            work = job.assignment.work
            snapshot = self.stations.get(work.station)
            if (snapshot is None or snapshot.pipe_connected is None
                    or not 0 <= now_sec - snapshot.stamp_sec
                    <= self.config.observation_max_age_sec):
                return f'[station={work.station}] 최신 배관 상태 미확인'
            if snapshot.pipe_connected and snapshot.tank_id != work.tank_id:
                return f'[station={work.station}] 연결 대상과 작업 IBC 불일치'
        return ''

    def status(self, now_sec: float) -> CoreStatus:
        """현재 상태 요약."""
        supervisor = self.supervisor
        return CoreStatus(
            self.run_id, 'RESETTING' if self._reset else self.controller.state.name,
            supervisor.mode,
            supervisor.leak_phase.name if supervisor.leak_phase else '',
            supervisor.incident_id or '', supervisor.dispatch_allowed(now_sec),
            supervisor.safety_confirmed(now_sec), supervisor.tie_unresolved,
            self._recovery_blocker(now_sec) if supervisor.mode == SafetyMode.RECOVERING else '',
            supervisor.reason)

    # ---- 내부 ----------------------------------------------------------------
    def _start_job(self, assignment: Assignment, now_sec: float) -> None:
        if assignment.work.kind == WorkKind.FILL:
            job: Union[_ForkliftJob, _FillJob] = _FillJob(assignment)
        else:
            job = _ForkliftJob(assignment, ForkliftSequence(
                assignment.key, assignment.work, now_sec, slots=self.slots))
        self.jobs[assignment.key] = job
        self.controller.receive(assignment.key, CommandPhase.ACCEPTED, now_sec)
        self._record_task_history('task_started', assignment)

    def _record_history(self, kind: str, **fields: str) -> None:
        self._history_events.append({'kind': kind, 'run_id': self.run_id, **fields})

    def take_history_events(self) -> list[dict[str, str]]:
        """노드가 저장 계층으로 전달할 이력 이벤트를 꺼낸다."""
        events, self._history_events = self._history_events, []
        return events

    def _record_task_history(self, kind: str, assignment: Assignment, **fields: str) -> None:
        work = assignment.work
        self._record_history(
            kind, task_id=assignment.key.command_id, zone=work.station,
            task_type='waste_fill' if work.kind is WorkKind.FILL else 'tank_transport',
            tank_id=work.tank_id, **fields)

    def _advance(self, job: Union[_ForkliftJob, _FillJob], now_sec: float) -> None:
        if isinstance(job, _FillJob):
            if job.done or job.faulted or job.sent_key is not None:
                return
            work = job.assignment.work
            operation = job.operations[job.index]
            job.sent_key = step_key_for(job.assignment.key, job.attempt, job.index,
                                        operation.name.lower())
            self._outbox.append(FacilityCommand(
                job.sent_key, operation, work.station, work.tank_id, self.config.target_fill_l))
            return
        sequence = job.sequence
        if sequence.state == SequenceState.AWAITING_PRE_LIFT:
            lift = next(step for step in sequence.steps if step.action == LIFT_ACTION)
            check = self._pre_lift_check(job.assignment.work.tank_id, now_sec)
            if check is None or not sequence.confirm_pre_lift(lift.step_key, check, now_sec):
                return
        step = sequence.active_step
        if step is not None and job.sent_key != step.step_key:
            job.sent_key = step.step_key
            self._outbox.append(ForkliftCommand(step))

    def _pre_lift_check(self, tank_id: str, now_sec: float) -> Optional[PreLiftCheck]:
        """인양 직전 확인을 시설·IBC 관측으로 만든다. 관측이 없거나 오래되면 None(대기)."""
        snapshot = self.world.snapshot(now_sec, self.config.observation_max_age_sec)
        if snapshot is None:
            return None
        tank = next((t for t in snapshot if t.tank_id == tank_id), None)
        stations = [self.stations.get(station_id) for station_id in STATIONS]
        if tank is None or any(
                s is None or now_sec - s.stamp_sec > self.config.observation_max_age_sec
                or s.pipe_connected is None for s in stations):
            return None
        connected = any(s.pipe_connected and s.tank_id == tank_id for s in stations)
        return PreLiftCheck(tank_id, tank.location, not connected)

    def _finish_jobs(self, now_sec: float) -> None:
        for key, job in list(self.jobs.items()):
            if job.faulted:
                self.controller.receive(key, CommandPhase.FAILED, now_sec)
                self.events.append(f'[task={key.command_id}] 작업 실패')
                self._record_task_history('task_finished', job.assignment,
                                          result='failed', failure_code='TASK_FAILED')
                del self.jobs[key]
            elif job.done and self.controller.receive(key, CommandPhase.SUCCEEDED, now_sec):
                work = job.assignment.work
                self.events.append(
                    f'[task={key.command_id}][tank={work.tank_id}] {work.kind.name} 완료')
                self._record_task_history('task_finished', job.assignment, result='success')
                del self.jobs[key]

    def _resume_fill(self, plan: ResumePlan, now_sec: float) -> None:
        for job in self.jobs.values():
            if isinstance(job, _FillJob) and job.assignment.work.station == plan.station_id:
                job.attempt += 1
                job.sent_key = None
                job.faulted = False
                snapshot = self.stations.get(plan.station_id)
                connected = (
                    snapshot is not None and snapshot.pipe_connected is True
                    and snapshot.tank_id == job.assignment.work.tank_id
                    and 0 <= now_sec - snapshot.stamp_sec
                    <= self.config.observation_max_age_sec)
                if connected:
                    # 배관을 자동 해체하지 않으므로 연결된 주입은 잔량 재주입으로
                    # 이어간다. 잔량이 없으면(이미 찬 경우) 해제 단계로 넘어간다.
                    fill_index = job.operations.index(FacilityOp.FILL)
                    job.index = (fill_index if plan.remaining_l > 0
                                 else job.operations.index(FacilityOp.DISCONNECT))
                    continue
                # 실제 관측상 이미 분리된 경우의 방어: 잔량이 있으면 연결부터,
                # 없으면 끝이다.
                job.index = 0 if plan.remaining_l > 0 else len(job.operations)

    def _rewind_unplugged_fills(self, planned: set[str]) -> None:
        """복구 계획이 없는 작업은 실제 분리 관측에 맞춰 단계를 조정한다."""
        for job in self.jobs.values():
            if not isinstance(job, _FillJob) or job.done or job.index == 0:
                continue
            station = job.assignment.work.station
            snapshot = self.stations.get(station)
            if station in planned or snapshot is None or snapshot.pipe_connected is not False:
                continue
            filled = job.index > job.operations.index(FacilityOp.FILL)
            job.index = len(job.operations) if filled else 0
            job.attempt += 1
            job.sent_key = None
            job.faulted = False
            self.events.append(f'[task={job.assignment.key.command_id}][station={station}] '
                               + ('주입 완료 상태, 실제 분리 관측' if filled
                                  else '배관 풀림, 연결부터 다시'))

    def _queue_actions(self, actions: tuple[SafetyAction, ...], now_sec: float) -> None:
        incident = self.supervisor.incident_id or ''
        if (incident and incident not in self._history_closed_incidents
                and self.supervisor.mode in (SafetyMode.HOLD, SafetyMode.ESTOP)):
            self._history_closed_incidents.add(incident)
            self._record_history('leak_finished', incident_id=incident, result='failed',
                                 failure_code=self.supervisor.mode.name)
        no_target = ''
        for action in actions:
            if action.kind == ActionKind.CUTOFF_SUPPLY:
                self._outbox.append(CutoffCommand(
                    CommandKey(self.run_id, SAFETY_TASK_ID, action.action_id),
                    action.target, action.reason))
            elif action.kind == ActionKind.CLOSE_IBC_VALVE and incident:
                tank_id, why = self._valve_target(incident, now_sec)
                if tank_id is None:
                    # target='ibc'로 내보내면 팀 계약(target=IBC ID)을 어기고, 아무도 응답하지 않아
                    # 누출원 확인 기한까지 기다리게 된다. 내보내지 않고 바로 정지한다(4차 동료 C-2).
                    no_target = f'[incident={incident}] 밸브 대상 IBC를 정할 수 없음: {why}'
                    self.errors.append(f'{no_target}. 정지합니다. 현장 확인 후 '
                                       'confirm_valve_closed → close_incident → reset')
                    continue
                # 마스터 로봇이 어느 IBC로 갈지 알도록 target을 IBC ID로 바꿔 발행한다.
                action = replace(action, target=tank_id)
                self._valve_targets[incident] = tank_id
                if self.config.valve_close_by == 'action':
                    self._outbox.append(
                        CloseValveCommand(incident, valve_id_for_tank(tank_id), tank_id))
            regions: tuple[Box, ...] = ()
            if action.kind == ActionKind.START_CLEANING and incident:
                regions = self.tracker.inspection_regions(incident)
            self._outbox.append(SafetyRequest(action, incident, regions))
            self.events.append(f'[action={action.action_id}] {action.reason}')
        if no_target:
            self._queue_actions(self.supervisor.request_stop(now_sec, no_target), now_sec)

    def _carried_tanks(self) -> list[str]:
        """지게차가 인양했고 아직 내려놓지 않은(하강 단계 미완료) IBC 목록."""
        return sorted(job.assignment.work.tank_id for job in self.jobs.values()
                      if isinstance(job, _ForkliftJob) and job.sequence.carrying)

    def _valve_target(self, incident_id: str, now_sec: float) -> tuple[Optional[str], str]:
        """
        밸브를 닫을 IBC와, 정하지 못했으면 그 이유.

        유출 영역 중심에서 valve_target_max_distance_m 안에 있는, 액체가 든 IBC만 후보다.
          - 놓인 IBC: 칸 좌표로 거리를 잰다. 액체가 든 IBC는 FULL·DISCONNECTED·RETURNED
            단계이거나 이번 실행에서 작업장 실제량이 0보다 컸던 IBC다.
          - 회수 중 들고 있는 IBC: 마지막·지금 단계 목표 칸을 잇는 선분까지 거리로 잰다
            (이동 중에는 그 사이 어딘가에 있다). 빈 IBC를 반입 중이면 대상이 아니다.
        다음이면 단정하지 않고 None(운영자 확인)이다: 후보 없음, 운반 중 IBC와 놓인 IBC가
        함께 근처, 가장 가까운 두 후보의 거리 차이가 valve_target_ambiguity_m보다 작음.
        4·5차 평가 C1·I1·I2: 거리·모호 판정 없이 고르면 다른 IBC의 보고를 밸브 폐쇄로 받는다.
        """
        regions = self.tracker.inspection_regions(incident_id)
        if not regions:
            return None, '유출 영역 없음'
        center = (sum((r.x_min_m + r.x_max_m) / 2 for r in regions) / len(regions),
                  sum((r.y_min_m + r.y_max_m) / 2 for r in regions) / len(regions))
        carried = self._carried_candidates(center)
        placed = self._placed_candidates(center, now_sec)
        if placed is None and not carried:
            return None, 'IBC 관측 끊김'
        placed = placed or []
        if carried and placed:
            return None, (f'운반 중 IBC({", ".join(t for _, t in carried)})와 놓인 IBC'
                          f'({", ".join(t for _, t in placed)})가 모두 근처')
        candidates = sorted(carried or placed)
        if not candidates:
            return None, (f'유출 {self.config.valve_target_max_distance_m:.1f} m 안에 '
                          '액체가 든 IBC 없음')
        margin_m = self.config.valve_target_ambiguity_m
        if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < margin_m:
            return None, (f'{candidates[0][1]}·{candidates[1][1]} 거리 차이가 '
                          f'{margin_m:.1f} m보다 작아 어느 IBC인지 단정할 수 없음')
        return candidates[0][1], ''

    def _carried_candidates(self, center: tuple[float, float]) -> list[tuple[float, str]]:
        """회수 중 들고 있는 IBC 가운데 유출 근처인 것: (거리 m, IBC ID)."""
        limit_m = self.config.valve_target_max_distance_m
        found = []
        for job in self.jobs.values():
            if not (isinstance(job, _ForkliftJob) and job.sequence.carrying
                    and job.assignment.work.kind == WorkKind.RETURN):
                continue
            points = job.sequence.possible_locations
            distance_m = _segment_distance(center, points[0], points[-1])
            if distance_m <= limit_m:
                found.append((distance_m, job.assignment.work.tank_id))
        return sorted(found)

    def _placed_candidates(self, center: tuple[float, float],
                           now_sec: float) -> Optional[list[tuple[float, str]]]:
        """놓인 액체 든 IBC 가운데 유출 근처인 것. IBC 관측이 끊겼으면 None."""
        snapshot = self.world.snapshot(now_sec, self.config.observation_max_age_sec)
        if snapshot is None:
            return None
        limit_m = self.config.valve_target_max_distance_m
        moving = set(self._carried_tanks())   # 칸 이름이 실제 위치가 아니므로 뺀다
        found = []
        for tank in snapshot:
            slot = self.slots.get(tank.location)
            has_liquid = (tank.phase in _LIQUID_PHASES
                          or tank.tank_id in self._tanks_with_liquid)
            if slot is None or not has_liquid or tank.tank_id in moving:
                continue
            distance_m = hypot(slot.x_m - center[0], slot.y_m - center[1])
            if distance_m <= limit_m:
                found.append((distance_m, tank.tank_id))
        return sorted(found)


# 액체가 들어 있는 것으로 보는 IBC 단계(가득 참, 배관 해제 후, 회수 완료).
_LIQUID_PHASES = frozenset({TankPhase.FULL, TankPhase.DISCONNECTED, TankPhase.RETURNED})


def _segment_distance(point: tuple[float, float], start: SlotLocation,
                      end: SlotLocation) -> float:
    """점에서 두 칸 좌표를 잇는 선분까지의 거리(m)."""
    dx, dy = end.x_m - start.x_m, end.y_m - start.y_m
    length_sq = dx * dx + dy * dy
    ratio = 0.0 if length_sq == 0 else max(0.0, min(1.0, (
        (point[0] - start.x_m) * dx + (point[1] - start.y_m) * dy) / length_sq))
    return hypot(point[0] - (start.x_m + ratio * dx), point[1] - (start.y_m + ratio * dy))


def _mark(ready: set[str], target: str, ok: bool) -> None:
    """초기 조건을 만족하면 넣고, 이후 관측이 어긋나면 다시 뺀다."""
    if ok:
        ready.add(target)
    else:
        ready.discard(target)


def tank_observation(tank_id: str, location: str, phase_name: str) -> Optional[TankObservation]:
    """단계 이름(EMPTY 등)을 TankObservation으로 바꾼다. 모르는 단계는 None."""
    try:
        return TankObservation(tank_id, location, TankPhase[phase_name])
    except KeyError:
        return None
