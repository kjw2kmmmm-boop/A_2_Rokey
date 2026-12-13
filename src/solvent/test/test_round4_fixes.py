"""
4차 코드 평가(전문가·냉정함·비평가·동료)에서 나온 1차 통합 안전 문제의 회귀 시험.

각 시험은 고치기 전 코드에서 실패해야 한다. 이름 앞 기호는 평가 보고서의 항목이다.
"""

from dataclasses import replace

from solvent.task_manager.normal_scheduler import TankObservation, TankPhase, WorkKind
from solvent.task_manager.safety_supervisor import ActionKind, LeakPhase, SafetyMode
from solvent.task_manager.task_manager_core import (
    _ForkliftJob,
    LeakReportKind,
    SafetyRequest,
)
from solvent.vision.spill_tracker import Box
from test_task_manager_flow import cycle, deliver, make_core, run_until, SPILL, start, STEP_SEC

# B 작업장(South_4, 10.9, 1.0) 앞 바닥. A 칸(10.9, 6.0)에서는 4 m 넘게 떨어져 있다.
B_SPILL = Box(10.6, 1.7, 11.0, 2.0)


def _carrying(core, kind: WorkKind):
    return next((job for job in core.jobs.values() if isinstance(job, _ForkliftJob)
                 and job.assignment.work.kind == kind and job.sequence.carrying), None)


def _point_box(x_m: float, y_m: float, half_m: float = 0.1) -> Box:
    return Box(x_m - half_m, y_m - half_m, x_m + half_m, y_m + half_m)


def _observe_with(core, world, lift_stopped=None) -> None:
    """관측을 넣되, lift_stopped를 주면 지게차 정지 여부만 그 값으로 바꾼다."""
    for s in world.stations():
        core.observe_station(s.station_id, s.stamp_sec, s.supply_flowing, s.pipe_connected,
                             s.tank_id, s.volume_l)
    for robot in world.robots():
        stopped = robot.stopped
        if lift_stopped is not None and robot.robot_id == 'lift':
            stopped = lift_stopped
        core.observe_robot(robot.robot_id, world.now, stopped, robot.forks_raised)


def _cycle_with(core, world, sent, lift_stopped=None) -> list:
    deliver(core, world, world.advance(STEP_SEC))
    _observe_with(core, world, lift_stopped)
    for t in world.tanks():
        core.observe_tank(t.stamp_sec, TankObservation(t.tank_id, t.location, t.phase))
    commands = core.tick(world.now)
    for command in commands:
        sent.append(command)
        deliver(core, world, [world.apply(command)])
    return commands


def _report_valve(core, world, sent) -> None:
    """밸브 요청 후 로봇처럼 누출원 해결을 다시 보내 밸브 폐쇄가 반영될 때까지 돌린다."""
    def step() -> bool:
        if core.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE:
            core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED,
                                  core.supervisor.incident_id)
        return core.supervisor.leak_phase == LeakPhase.AWAIT_TOOL
    run_until(core, world, sent, step)


def _stopped_hold(core, world, sent) -> None:
    core.stop(world.now, '시험 정지')
    run_until(core, world, sent, lambda: core.supervisor.safety_confirmed(world.now))


# ---- C1: 회수 중 IBC를 거리 확인 없이 밸브 대상으로 정함 ------------------------------------
def test_far_carried_tank_is_not_valve_target() -> None:
    """B에서 주입 중 B 앞 유출인데 지게차가 A의 IBC를 회수 중이면, 대상은 B의 IBC다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying(core, WorkKind.RETURN) is not None
              and (world.facility.query_station('B').volume_l or 0.0) > 0.0)
    carried = _carrying(core, WorkKind.RETURN).assignment.work.tank_id
    tank_at_b = world.facility.query_station('B').tank_id
    assert core.report_detection(world.leak_detection('cctv-se-1', B_SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested
              or core.supervisor.mode == SafetyMode.HOLD)
    target = core._valve_targets.get(core.supervisor.incident_id)
    assert target == tank_at_b and target != carried


def test_carried_and_placed_tank_both_near_is_ambiguous() -> None:
    """운반 위치는 어림값이라, 놓인 IBC와 함께 근처면 정하지 않고 운영자에게 넘긴다."""
    core, world = make_core()
    start(core, world)
    sent: list = []

    def ready():
        job = _carrying(core, WorkKind.RETURN)
        returned = [t for t in world.tanks() if t.phase == TankPhase.RETURNED]
        return job is not None and returned
    run_until(core, world, sent, ready)
    job = _carrying(core, WorkKind.RETURN)
    destination = job.sequence.steps[-1].location
    returned = next(t for t in world.tanks() if t.phase == TankPhase.RETURNED)
    other = core.slots[returned.location]
    spill = _point_box((destination.x_m + other.x_m) / 2, (destination.y_m + other.y_m) / 2)
    assert core.report_detection(world.leak_detection('cctv-aisle', spill), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD)
    assert core.supervisor.incident_id not in core._valve_targets
    assert any('모두 근처' in error for error in core.errors)


def test_carried_empty_tank_during_delivery_is_not_valve_target() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying(core, WorkKind.DELIVER) is not None)
    job = _carrying(core, WorkKind.DELIVER)
    here = job.sequence.possible_locations[0]
    spill = _point_box(here.x_m, here.y_m - 0.5)
    assert core.report_detection(world.leak_detection('cctv-aisle', spill), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD)
    assert core.supervisor.incident_id not in core._valve_targets


# ---- 동료 C-2, 전문가 2, 냉정함 3: 대상이 없으면 바로 정지와 운영자 호출 -----------------------
def test_no_valve_target_stops_immediately_and_calls_operator() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying(core, WorkKind.DELIVER) is not None)
    here = _carrying(core, WorkKind.DELIVER).sequence.possible_locations[0]
    detected_at = world.now
    assert core.report_detection(
        world.leak_detection('cctv-aisle', _point_box(here.x_m, here.y_m - 0.5)), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD)
    assert world.now - detected_at < core.config.inspect_source_timeout_sec / 2
    requests = [c.action for c in sent if isinstance(c, SafetyRequest)]
    assert any(a.kind == ActionKind.REQUEST_OPERATOR and '밸브 대상' in a.reason
               for a in requests)
    assert not any(a.kind == ActionKind.CLOSE_IBC_VALVE for a in requests)


# ---- 동료 C-1: 정지 중 리셋하는 동안 감지된 유출 ---------------------------------------------
def test_leak_detected_during_reset_fails_reset_and_keeps_incident() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    _stopped_hold(core, world, sent)
    run_until(core, world, sent, lambda: core.reset(world.now)[0], apply=False)
    assert core._reset is not None
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    for _ in range(5):
        cycle(core, world, sent)
    assert core._reset is None and core.run_id == 'flow-run'
    assert core.supervisor.mode == SafetyMode.HOLD and core.tracker.open_incidents
    assert not core.start(world.now)[0]


# ---- 비평가 C2: 같은 event_id 재발행 ----------------------------------------------------
def _leak_to_recovering(core, world, sent) -> None:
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


def test_same_event_id_resent_while_recovering_or_after_recovery_is_ignored() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    detection = world.leak_detection('cctv-ne-1', SPILL)
    assert core.report_detection(detection, world.now)[0]
    _leak_to_recovering(core, world, sent)
    core.report_detection(replace(detection, stamp_sec=world.now), world.now)   # CV 재발행
    cycle(core, world, sent)
    assert core.supervisor.mode == SafetyMode.RECOVERING
    run_until(core, world, sent, lambda: core.approve_recovery(world.now)[0])
    assert core.supervisor.mode == SafetyMode.CLEAR
    ok, reason = core.report_detection(replace(detection, stamp_sec=world.now), world.now)
    assert not ok and '종료된 사건' in reason
    cycle(core, world, sent)
    assert core.supervisor.mode == SafetyMode.CLEAR


# ---- 비평가 C3: 밸브 확인은 사건마다 ------------------------------------------------------
def test_second_incident_needs_its_own_valve_confirmation() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    first = core.supervisor.incident_id
    _report_valve(core, world, sent)
    assert core.supervisor.ibc_valve_closed
    assert core.report_detection(world.leak_detection('cctv-se-1', B_SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD
              and core.supervisor.safety_confirmed(world.now))
    ok, message = core.close_incident(world.now)
    assert not ok and '밸브' in message and first not in message   # 첫 사건은 확인됨
    assert core.confirm_valve_closed(world.now)[0]
    assert core.close_incident(world.now)[0]


def test_incident_after_close_needs_new_confirmation() -> None:
    """같은 실행에서 확인·종료 뒤 정지 중 새 사건이 생기면 다시 확인해야 한다(V22)."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    _stopped_hold(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    assert core.confirm_valve_closed(world.now)[0]
    assert core.close_incident(world.now)[0]
    assert core.report_detection(world.leak_detection('cctv-se-1', B_SPILL), world.now)[0]
    ok, message = core.close_incident(world.now)
    assert not ok and '밸브' in message


def test_confirm_valve_refused_during_leak_response() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    ok, message = core.confirm_valve_closed(world.now)
    assert not ok and 'HOLD' in message
    assert core.supervisor.incident_id not in core._valve_confirmed


# ---- 비평가: 밸브 보고 최소 지연 경계 -------------------------------------------------------
def test_valve_report_accepted_only_after_min_delay() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested)
    requested = core.supervisor.valve_requested_sec
    accepted_at = []

    def step() -> bool:
        ok, _ = core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED,
                                      core.supervisor.incident_id)
        if ok:
            accepted_at.append(world.now)
        return ok
    run_until(core, world, sent, step)
    delay = core.config.valve_report_min_delay_sec
    assert delay <= accepted_at[0] - requested < delay + STEP_SEC + 1e-9


# ---- 전문가 V24: HOLD 격상은 정지 기한이 지난 뒤에만 ---------------------------------------
def test_hold_escalation_waits_for_stop_timeout() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.stop(world.now, '시험 정지')
    stop_at = world.now
    early: list = []
    while world.now + STEP_SEC < stop_at + core.config.stop_timeout_sec:
        early += _cycle_with(core, world, sent, lift_stopped=False)
    assert not any(isinstance(c, SafetyRequest)
                   and c.action.kind == ActionKind.EMERGENCY_STOP_ROBOT for c in early)
    late: list = []
    for _ in range(3):
        late += _cycle_with(core, world, sent, lift_stopped=False)
    assert any(isinstance(c, SafetyRequest)
               and c.action.kind == ActionKind.EMERGENCY_STOP_ROBOT for c in late)


# ---- 동료 M19, 냉정함 누락 시험: 운영자 조작의 안전 조건 -------------------------------------
def test_resume_refused_while_robot_not_stopped() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.stop(world.now, '시험 정지')
    for _ in range(4):
        _cycle_with(core, world, sent, lift_stopped=False)
    ok, message = core.resume(world.now)
    assert not ok and core.supervisor.mode == SafetyMode.HOLD


def test_release_estop_refused_while_robot_not_stopped() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.emergency_stop(world.now)
    for _ in range(4):
        _cycle_with(core, world, sent, lift_stopped=False)
    assert not core.release_estop(world.now)[0]
    assert core.supervisor.mode == SafetyMode.ESTOP


def test_resume_refused_while_command_awaits_result() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    _stopped_hold(core, world, sent)
    job = next(j for j in core.jobs.values() if isinstance(j, _ForkliftJob)
               and j.sequence.active_step is not None)
    job.sent_key = job.sequence.active_step.step_key   # 결과를 기다리는 명령이 남은 상태
    assert job.awaiting
    ok, message = core.resume(world.now)
    assert not ok and '기다리는' in message


def test_start_refused_outside_clear() -> None:
    core, world = make_core()
    sent: list = []
    for _ in range(2):
        cycle(core, world, sent)
    core.emergency_stop(world.now)
    ok, message = core.start(world.now)
    assert not ok and '안전 상태' in message


# ---- 냉정함 I2, 동료 I-1: 끝난 사건의 누출 지속, 정지 중 보고 --------------------------------
def test_source_ongoing_for_finished_incident_stops() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.supervisor.last_incident_id = 'old-incident'
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_ONGOING, 'old-incident')
    assert ok and '정지' in message
    cycle(core, world, sent)
    assert core.supervisor.mode == SafetyMode.HOLD


def test_report_during_hold_is_acknowledged_without_resend() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    incident = core.supervisor.incident_id
    core.stop(world.now, '시험 정지')
    ok, message = core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)
    assert ok and '다시 보내지 마세요' in message
    assert core.supervisor.mode == SafetyMode.HOLD
