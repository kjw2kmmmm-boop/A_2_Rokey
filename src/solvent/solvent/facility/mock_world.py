"""
Isaac 대신 쓰는 Mock 세계 (순수 Python, ROS 비의존).

시설(MockFacility), IBC 6기, 지게차·마스터 로봇의 상태를 가상 시간으로 흉내 낸다.
Task Manager 코어의 명령을 받아 정해진 시간 뒤 결과를 돌려주고, 실제 상태를 관측값으로
내보낸다. mock_world_node가 이 클래스를 ROS로 감싸며, 시험에서도 그대로 쓴다.
시험용이므로 실제 밸브·로봇을 움직이지 않는다.
"""

from dataclasses import dataclass, field
from typing import Optional

from .mock_facility import (
    FILL_COMPLETE,
    FILL_STOPPED,
    FILL_STOPPING,
    MockFacility,
    VALVE_OPEN,
)
from ..task_manager.command_contract import CommandKey
from ..task_manager.normal_scheduler import STATIONS, TANK_ORDER, TankPhase
from ..task_manager.safety_supervisor import ActionKind
from ..task_manager.task_manager_core import (
    CancelCommand,
    CloseValveCommand,
    Command,
    command_id,
    CutoffCommand,
    FacilityCommand,
    FacilityOp,
    FORKLIFT_ID,
    ForkliftCommand,
    MASTER_ROBOT_ID,
    ResetCommand,
    SafetyRequest,
)
from ..vision.spill_tracker import AreaVerdict, Box, Detection

CARRIER = 'carrier'
FULL_L = 900.0


@dataclass(frozen=True)
class MockTiming:
    """동작별 소요 시간 (s)."""

    forklift_step_sec: float = 2.0
    facility_op_sec: float = 1.0
    close_valve_sec: float = 3.0
    cleaning_sec: float = 5.0


@dataclass(frozen=True)
class StationView:
    station_id: str
    stamp_sec: float
    supply_flowing: bool
    pipe_connected: bool
    tank_id: str
    volume_l: Optional[float]


@dataclass(frozen=True)
class TankView:
    tank_id: str
    stamp_sec: float
    location: str
    phase: TankPhase
    volume_l: float
    mass_kg: float


@dataclass(frozen=True)
class RobotView:
    robot_id: str
    stamp_sec: float
    stopped: bool
    forks_raised: Optional[bool]
    load_tank_id: str


@dataclass(frozen=True)
class Result:
    """명령 결과. kind는 forklift, facility, close_valve, clean 중 하나다."""

    kind: str
    key: Optional[CommandKey] = None
    success: bool = True
    incident_id: str = ''
    attempt: int = 0
    verdict: AreaVerdict = AreaVerdict.UNKNOWN
    remaining: tuple[Box, ...] = ()


def _center_quarter(region: Box) -> Box:
    """영역 가운데 1/4 크기. 청소 후 남은 오염을 흉내 낸다."""
    width = (region.x_max_m - region.x_min_m) / 4
    height = (region.y_max_m - region.y_min_m) / 4
    return Box(region.x_min_m + width, region.y_min_m + height,
               region.x_max_m - width, region.y_max_m - height)


@dataclass
class _Pending:
    due_sec: float
    command: Command
    attempt: int = 0


@dataclass
class MockWorld:
    """가상 시간으로 동작하는 시설·로봇 Mock. 시각은 facility.now_sec(초)를 쓴다."""

    timing: MockTiming = field(default_factory=MockTiming)
    clean_verdicts: list[AreaVerdict] = field(
        default_factory=lambda: [AreaVerdict.REMAIN, AreaVerdict.CLEAN])

    def __post_init__(self) -> None:
        self.facility = MockFacility()
        self.carrying: Optional[str] = None
        self.forks_raised = False
        self.stopped = {MASTER_ROBOT_ID: False, FORKLIFT_ID: False}
        self.operator_alarms: list[str] = []
        self._pending: list[_Pending] = []
        self._cutoffs: set[str] = set()
        self._fills: dict[str, CommandKey] = {}
        self._cleanings = 0
        for tank in TANK_ORDER:
            assert self.facility.register_tank(tank).success
            assert self.facility.move_tank(tank, tank).success

    @property
    def now(self) -> float:
        return self.facility.now_sec

    def reset(self) -> None:
        """초기 조건(6기 빈 IBC 원위치, 작업장 비움, 로봇 정지)으로 되돌린다. 시계는 이어 간다."""
        now_sec = self.now
        self.__post_init__()
        assert self.facility.advance(now_sec).success

    # ---- 명령 수신 ------------------------------------------------------------
    def apply(self, command: Command) -> Optional[Result]:
        """명령을 받는다. 바로 끝나는 실패는 결과를 반환하고, 나머지는 advance()에서 끝난다."""
        if isinstance(command, ForkliftCommand):
            self.stopped[FORKLIFT_ID] = False
            self._schedule(command, self.timing.forklift_step_sec)
        elif isinstance(command, FacilityCommand):
            return self._apply_facility(command)
        elif isinstance(command, CutoffCommand):
            self.facility.request_stop(command.station_id, command.reason)
            self._cutoffs.add(command.station_id)
        elif isinstance(command, CloseValveCommand):
            self._schedule(command, self.timing.close_valve_sec)
        elif isinstance(command, SafetyRequest):
            return self._apply_safety(command)
        elif isinstance(command, ResetCommand):
            self.reset()
        elif isinstance(command, CancelCommand):
            return self._cancel(command.command_id)
        return None

    def _cancel(self, identifier: str) -> Optional[Result]:
        """진행 중 명령을 취소한다. 실제 장치처럼 중단 결과(실패)로 끝낸다."""
        for pending in self._pending:
            if command_id(pending.command) == identifier:
                self._pending.remove(pending)
                command = pending.command
                if isinstance(command, ForkliftCommand):
                    self.stopped[FORKLIFT_ID] = True
                    return Result('forklift', command.step.step_key, False)
                if isinstance(command, FacilityCommand):
                    return Result('facility', command.key, False)
                if isinstance(command, CloseValveCommand):
                    return Result('close_valve', success=False, incident_id=command.incident_id)
        for station_id, key in self._fills.items():
            if identifier == f'facility:{key.run_id}/{key.task_id}/{key.command_id}':
                # 주입 취소는 공급을 멈추고, 결과는 FILL_STOPPED(실패)로 advance()에서 나온다.
                self.facility.request_stop(station_id, '주입 취소')
                self._cutoffs.add(station_id)
        return None

    def _schedule(self, command: Command, delay_sec: float, attempt: int = 0) -> None:
        self._pending.append(_Pending(self.now + delay_sec, command, attempt))

    def _apply_facility(self, command: FacilityCommand) -> Optional[Result]:
        if command.operation == FacilityOp.FILL:
            result = self.facility.begin_fill(command.station_id, command.tank_id,
                                              command.target_l)
            if not result.success:
                return Result('facility', command.key, False)
            self._fills[command.station_id] = command.key
            return None
        self._schedule(command, self.timing.facility_op_sec)
        return None

    def _apply_safety(self, request: SafetyRequest) -> Optional[Result]:
        kind = request.action.kind
        if kind in (ActionKind.SAFE_STOP_ROBOT, ActionKind.EMERGENCY_STOP_ROBOT):
            robot = request.action.target
            self.stopped[robot] = True
            if robot == FORKLIFT_ID:
                # 진행 중인 지게차 단계는 중단 결과로 끝난다.
                aborted = [p for p in self._pending if isinstance(p.command, ForkliftCommand)]
                self._pending = [p for p in self._pending if p not in aborted]
                if aborted:
                    return Result('forklift', aborted[0].command.step.step_key, False)
        elif kind == ActionKind.LOWER_FORKS:
            self.forks_raised = False
        elif kind == ActionKind.START_CLEANING:
            attempt = int(request.action.action_id.rsplit('/a', 1)[1])
            self._schedule(request, self.timing.cleaning_sec, attempt)
        elif kind == ActionKind.REQUEST_OPERATOR:
            self.operator_alarms.append(request.action.reason)
        return None

    # ---- 시간 진행 ------------------------------------------------------------
    def advance(self, dt_sec: float) -> list[Result]:
        """가상 시간을 진행하고 끝난 명령의 결과를 돌려준다."""
        for station_id in sorted(self._cutoffs):
            # 차단 요청 다음 주기에 실제 공급이 멈춘다고 가정한다.
            self.facility.observe_supply_stopped(station_id)
        self._cutoffs.clear()
        self.facility.advance(dt_sec)
        results = self._finished_fills()
        due = [p for p in self._pending if p.due_sec <= self.now]
        self._pending = [p for p in self._pending if p.due_sec > self.now]
        for pending in due:
            results.append(self._complete(pending))
        return results

    def _finished_fills(self) -> list[Result]:
        results = []
        for station_id, key in list(self._fills.items()):
            state = self.facility.query_station(station_id).fill_state
            if state == FILL_COMPLETE:
                results.append(Result('facility', key, True))
            elif state == FILL_STOPPED:
                results.append(Result('facility', key, False))
            if state in (FILL_COMPLETE, FILL_STOPPED):
                del self._fills[station_id]
        return results

    def _complete(self, pending: _Pending) -> Result:
        command = pending.command
        if isinstance(command, ForkliftCommand):
            return Result('forklift', command.step.step_key, self._forklift_effect(command))
        if isinstance(command, FacilityCommand):
            if command.operation == FacilityOp.CONNECT:
                ok = self.facility.connect_pipe(command.station_id, command.tank_id).success
            elif command.operation == FacilityOp.DISCONNECT:
                ok = self.facility.disconnect_pipe(command.station_id).success
            else:
                ok = False
            return Result('facility', command.key, ok)
        if isinstance(command, CloseValveCommand):
            return Result('close_valve', success=True, incident_id=command.incident_id)
        verdict = self.clean_verdicts[min(self._cleanings, len(self.clean_verdicts) - 1)]
        self._cleanings += 1
        remaining = ()
        if verdict == AreaVerdict.REMAIN and command.regions:
            remaining = (_center_quarter(command.regions[0]),)
        return Result('clean', incident_id=command.incident_id, attempt=pending.attempt,
                      verdict=verdict, remaining=remaining)

    def _forklift_effect(self, command: ForkliftCommand) -> bool:
        step = command.step
        tank_id = step.command.task_id
        if step.action == 'lift':
            if not self.facility.can_move_tank(tank_id).success:
                return False
            self.facility.move_tank(tank_id, CARRIER)
            self.carrying, self.forks_raised = tank_id, True
        elif step.action == 'lower':
            if self.carrying != tank_id or not self.facility.move_tank(
                    tank_id, step.target).success:
                return False
            self.carrying, self.forks_raised = None, False
        return True

    # ---- 유출 ---------------------------------------------------------------
    def leak_detection(self, event_id: str, region: Box, frame_id: str = 'map',
                       camera_id: str = 'cctv_ne') -> Detection:
        """CCTV 바닥 유출 감지 한 건을 만든다."""
        return Detection(event_id, camera_id, 'floor', frame_id, self.now, (region,))

    # ---- 관측 ---------------------------------------------------------------
    def stations(self) -> list[StationView]:
        views = []
        for station_id in STATIONS:
            status = self.facility.query_station(station_id)
            flowing = status.valve_state == VALVE_OPEN or status.fill_state == FILL_STOPPING
            views.append(StationView(station_id, status.stamp_sec, flowing,
                                     status.tank_id is not None, status.tank_id or '',
                                     status.volume_l))
        return views

    def tanks(self) -> list[TankView]:
        views = []
        for tank_id in TANK_ORDER:
            status = self.facility.query_tank(tank_id)
            views.append(TankView(tank_id, status.stamp_sec, status.location_id or '',
                                  self._phase(status.location_id, status.volume_l,
                                              status.connected_station_id),
                                  status.volume_l, status.mass_kg))
        return views

    @staticmethod
    def _phase(location: Optional[str], volume_l: float,
               connected: Optional[str]) -> TankPhase:
        if location == CARRIER:
            return TankPhase.IN_TRANSIT
        if location in STATIONS:
            if connected is not None:
                return TankPhase.FULL if volume_l >= FULL_L else TankPhase.PLACED
            return TankPhase.DISCONNECTED if volume_l >= FULL_L else TankPhase.PLACED
        return TankPhase.RETURNED if volume_l >= FULL_L else TankPhase.EMPTY

    def robots(self) -> list[RobotView]:
        # 정지 요청을 받았거나 맡은 동작이 없으면 서 있다고 본다.
        forklift_busy = any(isinstance(p.command, ForkliftCommand) for p in self._pending)
        master_busy = any(isinstance(p.command, (CloseValveCommand, SafetyRequest))
                          for p in self._pending)
        return [
            RobotView(MASTER_ROBOT_ID, self.now,
                      self.stopped[MASTER_ROBOT_ID] or not master_busy, None, ''),
            RobotView(FORKLIFT_ID, self.now, self.stopped[FORKLIFT_ID] or not forklift_busy,
                      self.forks_raised, self.carrying or ''),
        ]
