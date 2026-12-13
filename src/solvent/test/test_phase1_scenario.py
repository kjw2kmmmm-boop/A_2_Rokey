"""
1차 축소 통합 시나리오를 Isaac 없이 Mock 부품만으로 끝까지 실행한다.

phase1_integration_summary.md의 운영 스토리(정상 운영 → 유출 인터럽트 →
제거·재검증 → 복구·완료)를 따른다. 정상 배정(NormalController), 지게차 단계
(ForkliftSequence), 시설(MockFacility), 안전 감독기, 유출 추적기, 청소 계획,
이력(MockHistory)이 실제로 맞물리는지 확인하는 것이 목적이다.
단위 테스트가 이미 다루는 예외 경로는 반복하지 않는다.
"""

from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Optional

from solvent.facility.mock_facility import MockFacility, VALVE_OPEN
from solvent.history.mock_history import HistoryEvent, MockHistory
from solvent.task_manager.cleaning_plan import (
    apply_clean_verdict,
    approve_recovery_with_tracker,
    cleaning_targets,
)
from solvent.task_manager.command_contract import CommandPhase
from solvent.task_manager.forklift_adapter import (
    FACILITY_SLOTS_FILE,
    ForkliftSequence,
    LIFT_ACTION,
    load_facility_slots,
    PreLiftCheck,
    SequenceState,
)
from solvent.task_manager.normal_controller import Assignment, NormalController, RunState
from solvent.task_manager.normal_scheduler import (
    STATIONS,
    TANK_ORDER,
    TankObservation,
    TankPhase,
    WorkKind,
)
from solvent.task_manager.safety_supervisor import (
    ActionKind,
    LeakCause,
    LeakPhase,
    RobotObservation,
    SafetyAction,
    SafetyMode,
    SafetySupervisor,
    StationObservation,
)
from solvent.task_manager.task_config import load_task_config, TASK_CONFIG_FILE
from solvent.task_manager.world_state import WorldState
from solvent.vision.spill_tracker import AreaVerdict, Box, Detection, Entry, SpillTracker

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
RUN = 'phase1-run'
FRAME = 'map'
MASTER = 'master'
FORKLIFT = 'forklift'
STATION_SET = frozenset(STATIONS)
STEP_SEC = 1.0
TARGET_L = 900.0
FULL_MASS_KG = 1032.0
RUN_START = datetime(2026, 12, 12, tzinfo=timezone.utc)
# A 작업장 앞 바닥 웅덩이(가정 좌표, m)와 그 위를 지나려는 마스터 로봇 차체
SPILL = Box(9.6, 4.2, 10.0, 4.5)
MASTER_FOOTPRINT_OVER_SPILL = Box(9.5, 4.0, 10.1, 4.7)
MAX_LOOP = 5000


class Phase1Harness:
    """Isaac 대신 Mock 부품을 묶고, 감독기 동작 요청을 Mock 장치에 실행한다."""

    def __init__(self) -> None:
        # 노드와 같은 config 파일을 써서 잠정 파라미터로도 시나리오가 끝나는지 확인한다.
        self.config = config = load_task_config(CONFIG_DIR / TASK_CONFIG_FILE)
        self.slots = load_facility_slots(CONFIG_DIR / FACILITY_SLOTS_FILE)
        self.facility = MockFacility()
        self.world = WorldState(RUN)
        self.controller = NormalController(
            self.world, config.observation_max_age_sec, config.command_timeout_sec,
            config.stop_timeout_sec)
        self.supervisor = SafetySupervisor(
            RUN, STATIONS, (MASTER, FORKLIFT), FORKLIFT, 0.0,
            config.observation_max_age_sec, config.cutoff_timeout_sec,
            config.cutoff_max_attempts, config.step_timeout_sec, config.priority_window_sec,
            rollback_timeout_sec=config.rollback_timeout_sec,
            cleaning_timeout_sec=config.cleaning_timeout_sec)
        self.tracker = SpillTracker(
            RUN, FRAME, config.spill_region_max_age_sec, config.spill_clearance_m,
            config.future_tolerance_sec)
        self.history = MockHistory()
        self.tanks = {tank: TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER}
        self.robot_stopped = {MASTER: False, FORKLIFT: False}
        self.pending_cutoffs: set[str] = set()
        self.cleaning_requests: list[SafetyAction] = []
        self.operator_alarms: list[SafetyAction] = []
        for tank in TANK_ORDER:
            assert self.facility.register_tank(tank).success
            assert self.facility.move_tank(tank, tank).success

    # ---- 시간·관측 ----------------------------------------------------------
    @property
    def now(self) -> float:
        return self.facility.now_sec

    def record(self, event_id: str, event_type: str, payload: str) -> None:
        stamp = RUN_START + timedelta(seconds=self.now)
        result = self.history.append(HistoryEvent(
            event_id, event_type, stamp.strftime('%Y-%m-%dT%H:%M:%S.%fZ'), payload))
        assert result.success, result.message

    def observe(self) -> None:
        """Mock 장치의 실제 상태를 감독기와 World State에 전달한다."""
        now = self.now
        for station_id in STATIONS:
            status = self.facility.query_station(station_id)
            assert self.supervisor.observe_station(RUN, status.stamp_sec, StationObservation(
                station_id, status.valve_state == VALVE_OPEN,
                status.tank_id is not None, status.volume_l or 0.0))
        for robot_id, stopped in self.robot_stopped.items():
            forks = False if robot_id == FORKLIFT else None
            assert self.supervisor.observe_robot(
                RUN, now, RobotObservation(robot_id, stopped, forks))
        for tank in self.tanks.values():
            assert self.world.observe_tank(RUN, now, tank)

    def step(self, dt_sec: float = STEP_SEC) -> None:
        """가상 시간을 진행하고 관측을 보낸 뒤 감독기 요청을 실행한다."""
        for station_id in sorted(self.pending_cutoffs):
            # 차단 요청 다음 주기에 실제 공급 정지가 관측된다고 가정한다.
            assert self.facility.observe_supply_stopped(station_id).success
        self.pending_cutoffs.clear()
        assert self.facility.advance(dt_sec).success
        self.observe()
        self.execute(self.supervisor.tick(self.now))

    def execute(self, actions: tuple[SafetyAction, ...]) -> None:
        """감독기 동작 요청을 Mock 장치에 적용한다. 완료 판단은 다음 관측으로 한다."""
        for action in actions:
            if action.kind == ActionKind.CUTOFF_SUPPLY:
                assert self.facility.request_stop(action.target, action.reason).success
                self.pending_cutoffs.add(action.target)
            elif action.kind in (ActionKind.SAFE_STOP_ROBOT, ActionKind.EMERGENCY_STOP_ROBOT):
                self.robot_stopped[action.target] = True
            elif action.kind == ActionKind.ROLLBACK_PIPE:
                assert self.facility.disconnect_pipe(action.target).success
            elif action.kind == ActionKind.START_CLEANING:
                self.cleaning_requests.append(action)
            elif action.kind == ActionKind.REQUEST_OPERATOR:
                self.operator_alarms.append(action)
            # LOWER_FORKS: 포크는 이미 내려가 있다고 관측하므로 할 일이 없다.

    def set_tank(self, tank_id: str, location: str, phase: TankPhase) -> None:
        self.tanks[tank_id] = replace(self.tanks[tank_id], location=location, phase=phase)

    # ---- 정상 작업 실행 ------------------------------------------------------
    def run_forklift(self, assignment: Assignment) -> None:
        """반입·회수를 지게차 단계로 실행한다. 인양 전 확인은 시설 배관 상태로 한다."""
        work = assignment.work
        sequence = ForkliftSequence(assignment.key, work, self.now, slots=self.slots)
        lift = next(step for step in sequence.steps if step.action == LIFT_ACTION)
        source = lift.target
        destination = work.station if work.kind == WorkKind.DELIVER else work.tank_id
        for _ in range(len(sequence.steps) + 1):
            if sequence.state == SequenceState.AWAITING_PRE_LIFT:
                disconnected = self.facility.can_move_tank(work.tank_id).success
                assert sequence.confirm_pre_lift(lift.step_key, PreLiftCheck(
                    work.tank_id, source, disconnected), self.now)
                self.set_tank(work.tank_id, source, TankPhase.IN_TRANSIT)
            step = sequence.active_step
            if step is None:
                break
            self.step()
            assert sequence.report(step.step_key, CommandPhase.SUCCEEDED, self.now)
        assert sequence.state == SequenceState.COMPLETED, sequence.reason
        assert self.facility.move_tank(work.tank_id, destination).success
        if work.kind == WorkKind.DELIVER:
            self.set_tank(work.tank_id, destination, TankPhase.PLACED)
        else:
            self.set_tank(work.tank_id, destination, TankPhase.RETURNED)

    def run_fill(self, assignment: Assignment, leak_at_l: Optional[float]) -> None:
        """배관 연결 → 주입 → (선택) 유출 대응 → 잔량 재주입 → 해제."""
        tank_id, station_id = assignment.work.tank_id, assignment.work.station
        assert self.facility.connect_pipe(station_id, tank_id).success
        assert self.facility.begin_fill(station_id, tank_id, TARGET_L).success
        leak_handled = leak_at_l is None
        for _ in range(MAX_LOOP):
            status = self.facility.query_station(station_id)
            if status.tank_id is not None and status.volume_l >= TARGET_L:
                break
            if not leak_handled and status.volume_l >= leak_at_l:
                self.handle_leak(station_id, tank_id)
                leak_handled = True
                continue
            self.step()
        tank = self.facility.query_tank(tank_id)
        assert tank.volume_l == TARGET_L and round(tank.mass_kg, 6) == FULL_MASS_KG
        assert self.facility.disconnect_pipe(station_id).success
        self.set_tank(tank_id, station_id, TankPhase.DISCONNECTED)

    def execute_assignment(self, assignment: Assignment, leak_at_l: Optional[float]) -> None:
        key = assignment.key
        assert self.controller.receive(key, CommandPhase.ACCEPTED, self.now)
        if assignment.work.kind == WorkKind.FILL:
            self.run_fill(assignment, leak_at_l)
        else:
            self.run_forklift(assignment)
        self.step()
        assert self.controller.receive(key, CommandPhase.SUCCEEDED, self.now)
        self.record(f'{RUN}/{key.command_id}', '작업',
                    f'{assignment.work.kind.name} {assignment.work.tank_id}')

    def run(self, leak_at_l: Optional[float] = None, leak_tank: str = TANK_ORDER[0]) -> None:
        """명시적 Start 후 6기를 원위치까지 처리한다."""
        self.observe()
        assert self.controller.prepare(self.now, True)
        assert self.controller.start(self.now, True)
        for _ in range(MAX_LOOP):
            assert self.supervisor.dispatch_allowed(self.now)
            assignments = self.controller.dispatch(
                self.now, STATION_SET, STATION_SET, STATION_SET)
            if self.controller.state == RunState.COMPLETED:
                return
            assert assignments, self.controller.state
            for assignment in assignments:
                leak = (leak_at_l if assignment.work.kind == WorkKind.FILL
                        and assignment.work.tank_id == leak_tank else None)
                self.execute_assignment(assignment, leak)
            self.step()
        raise AssertionError('시나리오가 끝나지 않았습니다.')

    # ---- 유출 인터럽트 --------------------------------------------------------
    def handle_leak(self, station_id: str, tank_id: str) -> None:
        """CP-01 감지 → 차단·롤백 → CP-02 청소(REMAIN 후 CLEAN) → 복구·잔량 재주입."""
        result = self.tracker.report_detection(
            Detection('cctv-ne-floor-1', 'cctv_ne', 'floor', FRAME, self.now, (SPILL,)),
            self.now)
        incident = result.incident_id
        self.record(f'{RUN}/{incident}/detected', '누출', f'station={station_id}')
        self.execute(self.supervisor.detect_leak(self.now, incident, LeakCause.SUPPLY_LINE))
        assert not self.supervisor.dispatch_allowed(self.now)
        assert self.tracker.entry(self.now, MASTER_FOOTPRINT_OVER_SPILL) == Entry.BLOCKED

        for _ in range(10):
            if self.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE:
                break
            self.step()
        assert self.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
        assert all(self.robot_stopped.values())
        stopped = self.facility.query_tank(tank_id)
        assert 0.0 < stopped.volume_l < TARGET_L and stopped.connected_station_id is None
        assert not self.facility.query_station(station_id).valve_state == VALVE_OPEN

        self.execute(self.supervisor.report_source(self.now, incident, True))
        self.execute(self.supervisor.report_tool_ready(self.now, incident))
        assert len(self.cleaning_requests) == 1
        assert cleaning_targets(self.tracker.contamination(self.now), self.config.nozzle_radius_m)

        self.step()
        remaining = (Box(9.7, 4.3, 9.8, 4.4),)
        self.execute(apply_clean_verdict(
            self.tracker, self.supervisor, self.now, incident, 1, FRAME, self.now,
            AreaVerdict.REMAIN, remaining))
        self.record(f'{RUN}/{incident}/clean-a1', '청소', 'REMAIN')
        assert len(self.cleaning_requests) == 2
        assert self.cleaning_requests[1].action_id.endswith('/a2')

        self.step()
        assert apply_clean_verdict(
            self.tracker, self.supervisor, self.now, incident, 2, FRAME, self.now,
            AreaVerdict.CLEAN) == ()
        self.record(f'{RUN}/{incident}/clean-a2', '청소', 'CLEAN')
        assert self.supervisor.mode == SafetyMode.RECOVERING

        self.step()
        plans = approve_recovery_with_tracker(self.tracker, self.supervisor, self.now, True)
        assert [(plan.station_id, plan.remaining_l) for plan in plans] == [
            (station_id, TARGET_L - stopped.volume_l)]
        assert self.supervisor.mode == SafetyMode.CLEAR
        assert self.tracker.open_incidents == ()
        self.record(f'{RUN}/{incident}/recovered', '누출', f'remaining={plans[0].remaining_l}')

        self.robot_stopped = {MASTER: False, FORKLIFT: False}
        assert self.facility.connect_pipe(station_id, tank_id).success
        assert self.facility.begin_fill(station_id, tank_id, TARGET_L).success
        assert self.facility.query_tank(tank_id).volume_l == stopped.volume_l


def test_phase1_normal_run_completes_six_tanks() -> None:
    """정상 운영: 6기를 A/B로 반입·주입·회수하고 이력에 남긴다."""
    harness = Phase1Harness()
    harness.run()
    assert harness.controller.state == RunState.COMPLETED
    for tank in TANK_ORDER:
        status = harness.facility.query_tank(tank)
        assert status.location_id == tank and status.volume_l == TARGET_L
    assert len(harness.history) == len(TANK_ORDER) * 3
    assert harness.operator_alarms == []


def test_phase1_leak_interrupt_then_resume_and_complete() -> None:
    """유출 인터럽트: N_1 주입 중 유출 → 차단·청소 2회 → 잔량 재주입 → 6기 완료."""
    harness = Phase1Harness()
    harness.run(leak_at_l=300.0)
    assert harness.controller.state == RunState.COMPLETED
    assert harness.supervisor.mode == SafetyMode.CLEAR
    assert all(harness.facility.query_tank(tank).volume_l == TARGET_L for tank in TANK_ORDER)
    types = [event.event_type for event in harness.history.events()]
    assert types.count('누출') == 2 and types.count('청소') == 2
    assert types.count('작업') == len(TANK_ORDER) * 3
    assert harness.operator_alarms == []
