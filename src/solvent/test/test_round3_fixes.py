"""
3차 코드 평가(전문가·냉정함·비평가·동료)에서 나온 1차 통합 안전 문제의 회귀 시험.

각 시험은 고치기 전 코드에서 실패해야 한다. 시험 이름 앞의 기호는 평가 보고서의 항목이다.
"""

from dataclasses import replace

import pytest

from solvent.task_manager.command_contract import CommandKey
from solvent.task_manager.forklift_adapter import ForkliftSequence
from solvent.task_manager.node_guards import parse_leak_event
from solvent.task_manager.normal_controller import RunState
from solvent.task_manager.normal_scheduler import WorkKind, WorkProposal
from solvent.task_manager.safety_guard import CommandClass, SafetyGuard
from solvent.task_manager.safety_supervisor import ActionKind, LeakPhase, SafetyMode
from solvent.task_manager.task_manager_core import (
    _ForkliftJob,
    LeakReportKind,
    SafetyRequest,
)
from solvent.vision.spill_tracker import AreaVerdict, Box
from test_task_manager_flow import cycle, deliver, make_core, run_until, SPILL, start, STEP_SEC

# 저장 칸 N_1(3.1, 6.0)과 S_1(3.1, 1.0) 사이 통로. 가장 가까운 IBC까지 약 2.5 m이고 모두 빈 IBC다.
AISLE_SPILL = Box(3.0, 3.4, 3.2, 3.6)


def _fill_a_to(core, world, sent, volume_l: float = 300.0) -> None:
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= volume_l)


def _report_until_recovering(core, world, sent) -> None:
    """로봇 담당의 보고를 흉내 내며 청소가 끝나 복구 대기가 될 때까지 돌린다."""
    def step() -> bool:
        incident = core.supervisor.incident_id
        phase = core.supervisor.leak_phase
        if phase == LeakPhase.INSPECT_SOURCE:
            core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
        elif phase == LeakPhase.AWAIT_TOOL:
            core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)
        return core.supervisor.mode != SafetyMode.LEAK_RESPONSE
    run_until(core, world, sent, step)
    assert core.supervisor.mode == SafetyMode.RECOVERING, core.events[-5:]


def _carrying_return(core):
    return next((job for job in core.jobs.values() if isinstance(job, _ForkliftJob)
                 and job.assignment.work.kind == WorkKind.RETURN
                 and job.sequence.carrying), None)


def _stopped_hold(core, world, sent) -> None:
    core.stop(world.now, '시험 정지')
    run_until(core, world, sent, lambda: core.supervisor.safety_confirmed(world.now))


# ---- 전문가 3-1, 냉정함 N1: 밸브 대상 IBC 선택 --------------------------------------------
def test_valve_target_is_filled_tank_at_station() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    _fill_a_to(core, world, sent)
    tank_at_a = world.facility.query_station('A').tank_id
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested)
    assert core._valve_targets[core.supervisor.incident_id] == tank_at_a
    request = next(c for c in sent if isinstance(c, SafetyRequest)
                   and c.action.kind == ActionKind.CLOSE_IBC_VALVE)
    assert request.action.target == tank_at_a


def test_valve_target_not_chosen_when_only_empty_tanks_are_near() -> None:
    """예전에는 위치만 보고 가장 가까운 빈 IBC(N_1 또는 S_1)를 대상으로 정했다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    _fill_a_to(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-aisle', AISLE_SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD)
    assert core.supervisor.incident_id not in core._valve_targets
    assert any('밸브 대상 IBC를 정할 수 없음' in error for error in core.errors)
    # 4차 동료 C-2: target='ibc'인 밸브 요청은 나가지 않는다.
    assert not any(isinstance(c, SafetyRequest) and c.action.kind == ActionKind.CLOSE_IBC_VALVE
                   for c in sent)


def test_valve_target_is_carried_full_tank_during_return() -> None:
    """운반 중 누출(P1): 회수 중 들고 있는 가득 찬 IBC가 대상이다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying_return(core) is not None)
    carried = _carrying_return(core).assignment.work.tank_id
    assert core.report_detection(world.leak_detection('cctv-aisle', AISLE_SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested)
    assert core._valve_targets[core.supervisor.incident_id] == carried


def test_valve_target_distance_limit_comes_from_config() -> None:
    core, world = make_core()
    core.config = replace(core.config, valve_target_max_distance_m=0.5)
    start(core, world)
    sent: list = []
    _fill_a_to(core, world, sent)
    far = Box(9.0, 5.0, 9.2, 5.2)   # A 칸(10.4, 6.0)에서 약 1.6 m
    assert core.report_detection(world.leak_detection('cctv-ne-1', far), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD)
    assert core.supervisor.incident_id not in core._valve_targets


def test_forklift_sequence_carrying_between_lift_and_lower() -> None:
    work = WorkProposal(WorkKind.RETURN, 'N_1', 'A')
    core, _ = make_core()
    sequence = ForkliftSequence(CommandKey('r', 't', 'c'), work, 0.0, slots=core.slots)
    actions = [step.action for step in sequence.steps]
    lift, lower = actions.index('lift'), actions.index('lower')
    for index in range(len(actions) + 1):
        sequence._index = index
        assert sequence.carrying == (lift < index <= lower), index


# ---- 동료 C-1: 단계 기한 설정 연결 ----------------------------------------------------
def test_phase_timeouts_come_from_config() -> None:
    core, _ = make_core()
    timeouts = core.supervisor._phase_timeouts_sec
    assert timeouts[LeakPhase.INSPECT_SOURCE] == core.config.inspect_source_timeout_sec
    assert timeouts[LeakPhase.AWAIT_TOOL] == core.config.tool_ready_timeout_sec
    assert core.config.inspect_source_timeout_sec > core.config.step_timeout_sec


# ---- 비평가: 정지(HOLD) 중 로봇이 멈추지 않으면 비상정지 격상 ------------------------------
def test_hold_escalates_to_emergency_stop_when_robot_never_stops() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.stop(world.now, '시험 정지')
    commands: list = []
    stop_at = world.now
    while world.now < stop_at + core.config.stop_timeout_sec + 2 * STEP_SEC:
        deliver(core, world, world.advance(STEP_SEC))
        for s in world.stations():
            core.observe_station(s.station_id, s.stamp_sec, s.supply_flowing,
                                 s.pipe_connected, s.tank_id, s.volume_l)
        for robot in world.robots():      # 지게차가 정지 요청을 무시하고 계속 움직인다
            stopped = False if robot.robot_id == 'lift' else robot.stopped
            core.observe_robot(robot.robot_id, world.now, stopped, robot.forks_raised)
        commands += core.tick(world.now)
    kinds = [(c.action.kind, c.action.target) for c in commands if isinstance(c, SafetyRequest)]
    assert (ActionKind.EMERGENCY_STOP_ROBOT, 'lift') in kinds
    assert any(kind == ActionKind.REQUEST_OPERATOR and 'robot_unstopped' in target
               for kind, target in kinds)


# ---- 비평가 X1: 정지 중 감지된 사건도 밸브 확인 없이 닫지 않는다 --------------------------
def test_incident_detected_during_hold_needs_valve_confirmation() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    _stopped_hold(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    assert core.supervisor.incident_id is None and core.tracker.open_incidents
    ok, message = core.close_incident(world.now)
    assert not ok and '밸브' in message
    ok, message = core.confirm_valve_closed(world.now)
    assert ok, message
    ok, message = core.close_incident(world.now)
    assert ok, message


# ---- 비평가 X2: 복구 대기 중 같은 자리 재감지 교착 ---------------------------------------
def test_redetection_while_recovering_goes_to_hold() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    _fill_a_to(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    _report_until_recovering(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-2', SPILL), world.now)[0]
    cycle(core, world, sent)
    assert core.supervisor.mode == SafetyMode.HOLD
    assert any('재감지' in error for error in core.errors)


# ---- 비평가 X3, 냉정함 N4: 비상정지·정지 중 시간 되돌아감 ----------------------------------
def test_clock_rewind_refused_during_estop() -> None:
    core, world = make_core()
    start(core, world)
    core.emergency_stop(world.now)
    ok, _ = core.restart_after_clock_reset(1.0)
    assert not ok and core.supervisor.mode == SafetyMode.ESTOP and core.run_id == 'flow-run'


def test_clock_rewind_during_hold_keeps_hold() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    _stopped_hold(core, world, sent)
    ok, run_id = core.restart_after_clock_reset(1.0)
    assert ok and run_id == 'flow-run-r1'
    assert core.supervisor.mode == SafetyMode.HOLD
    assert not core.start(1.0)[0]


# ---- 전문가 4-1, 비평가 X5, 냉정함 N2: 운반 중 내려놓은 IBC ---------------------------------
def test_recovery_refused_when_tank_was_dropped_mid_transport() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying_return(core) is not None)
    carried = core._carried_tanks()
    assert core.report_detection(world.leak_detection('cctv-aisle', AISLE_SPILL), world.now)[0]
    _report_until_recovering(core, world, sent)
    ok, message = core.approve_recovery(world.now)
    assert not ok and carried[0] in message
    assert core.supervisor.mode == SafetyMode.HOLD


# ---- 비평가 B 잔여: 밸브 보고 최소 지연 -----------------------------------------------
def test_valve_report_before_min_delay_is_refused() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    _fill_a_to(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested)
    incident = core.supervisor.incident_id
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
    assert not ok and '지나지 않았습니다' in message
    assert core.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE


# ---- 동료 C-3: 재전송 보고는 accepted=True, 거절은 구체적 이유 -----------------------------
def test_resent_reports_are_acknowledged_and_clean_refusals_explain() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    _fill_a_to(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    incident = core.supervisor.incident_id
    ok, message = core.report_leak_step(world.now, LeakReportKind.CLEAN_RESULT, incident, 1,
                                        AreaVerdict.CLEAN)
    assert not ok and '청소 단계가 아닙니다' in message

    def source_reported() -> bool:
        if core.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE:
            core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
        return core.supervisor.leak_phase == LeakPhase.AWAIT_TOOL
    run_until(core, world, sent, source_reported)
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
    assert ok and '이미 반영됨' in message
    assert core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)[0]
    assert core.supervisor.leak_phase == LeakPhase.CLEANING
    ok, message = core.report_leak_step(world.now, LeakReportKind.CLEAN_RESULT, incident, 5,
                                        AreaVerdict.CLEAN)
    assert not ok and '시도 번호' in message
    ok, message = core.report_leak_step(world.now, LeakReportKind.CLEAN_RESULT, incident, 1,
                                        AreaVerdict.CLEAN, frame_id='odom')
    assert not ok and '좌표계' in message
    ok, message = core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)
    assert ok and '이미 반영됨' in message


def test_report_for_finished_incident_is_acknowledged() -> None:
    core, world = make_core()
    core.supervisor.last_incident_id = 'old-incident'
    ok, message = core.report_leak_step(world.now, LeakReportKind.TOOL_READY, 'old-incident')
    assert ok and '종료된 사건' in message
    ok, _ = core.report_leak_step(world.now, LeakReportKind.TOOL_READY, 'unknown')
    assert not ok


# ---- 비상정지는 배관 롤백도 취소 ------------------------------------------------------
def test_estop_cancels_rollback_but_hold_does_not() -> None:
    guard = SafetyGuard({'facility': 60.0})
    guard.cancels_on_mode(SafetyMode.LEAK_RESPONSE)
    guard.track('facility:rollback', 'facility', CommandClass.SAFETY, 0.0)
    assert guard.cancels_on_mode(SafetyMode.HOLD) == ()
    assert guard.cancels_on_mode(SafetyMode.ESTOP) == ('facility:rollback',)


# ---- /leak_event 큰 정수 -------------------------------------------------------------
@pytest.mark.parametrize('value', ['1' + '0' * 400, '-' + '9' * 400])
def test_parse_leak_event_rejects_huge_integer(value: str) -> None:
    text = f'{{"stage": "detected", "event_id": "e", "x": {value}, "y": 1.0}}'
    with pytest.raises(ValueError):
        parse_leak_event(text)


def test_controller_state_unchanged_by_refused_recovery() -> None:
    """복구 거절 뒤 배정기가 몰래 재개되지 않는다(정지 유지)."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying_return(core) is not None)
    assert core.report_detection(world.leak_detection('cctv-aisle', AISLE_SPILL), world.now)[0]
    _report_until_recovering(core, world, sent)
    core.approve_recovery(world.now)
    for _ in range(20):
        cycle(core, world, sent)
    assert core.supervisor.mode == SafetyMode.HOLD
    assert core.controller.state != RunState.COMPLETED
