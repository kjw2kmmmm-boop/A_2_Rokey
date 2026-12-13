"""
안전예외 관문 시험.

2026-12-13 코드 평가에서 재현된 구멍을 그대로 시험으로 만든다. 관문이 없으면 실패해야 한다.
"""

from solvent.task_manager.normal_controller import RunState
from solvent.task_manager.normal_scheduler import TANK_ORDER
from solvent.task_manager.safety_guard import CommandClass, GuardState, SafetyGuard
from solvent.task_manager.safety_supervisor import (
    LeakPhase,
    RobotObservation,
    SafetyMode,
    SafetySupervisor,
    StationObservation,
)
from solvent.task_manager.task_manager_core import (
    CancelCommand,
    CloseValveCommand,
    command_class,
    command_id,
    FORKLIFT_ID,
    ForkliftCommand,
    LeakReportKind,
)
from test_task_manager_flow import (
    cycle,
    deliver,
    make_core,
    MAX_STEPS,
    observe,
    run_until,
    SPILL,
    start,
    STEP_SEC,
)


def _state(mode=SafetyMode.CLEAR, running=True, hold=False, resetting=False) -> GuardState:
    return GuardState(mode, running, hold, resetting)


# ---- 관문 단위 ---------------------------------------------------------------------
def test_refusal_table() -> None:
    refusal = SafetyGuard.refusal
    for mode in SafetyMode:
        assert refusal(CommandClass.SAFETY, _state(mode)) == ''
        assert refusal(CommandClass.CANCEL, _state(mode)) == ''
    assert refusal(CommandClass.WORK, _state()) == ''
    assert refusal(CommandClass.WORK, _state(SafetyMode.HOLD))
    assert refusal(CommandClass.WORK, _state(SafetyMode.LEAK_RESPONSE))
    assert refusal(CommandClass.WORK, _state(running=False))
    assert refusal(CommandClass.WORK, _state(resetting=True))
    assert refusal(CommandClass.LEAK_RESPONSE, _state(SafetyMode.LEAK_RESPONSE)) == ''
    assert refusal(CommandClass.LEAK_RESPONSE, _state(SafetyMode.ESTOP))
    assert refusal(CommandClass.RESET, _state(SafetyMode.HOLD, resetting=True)) == ''
    assert refusal(CommandClass.RESET, _state(SafetyMode.ESTOP, resetting=True))
    assert refusal(CommandClass.RESET, _state(resetting=False))


def test_result_deadline_and_mode_cancels() -> None:
    guard = SafetyGuard({'forklift': 10.0})
    guard.cancels_on_mode(SafetyMode.CLEAR)
    guard.track('forklift:a', 'forklift', CommandClass.WORK, 0.0)
    guard.track('forklift:a', 'forklift', CommandClass.WORK, 5.0)   # 다시 보내도 기한 유지
    guard.track('other:b', 'other', CommandClass.WORK, 0.0)         # 기한 없는 종류는 추적 안 함
    assert guard.cancels_on_mode(SafetyMode.LEAK_RESPONSE) == ('forklift:a',)
    assert guard.cancels_on_mode(SafetyMode.LEAK_RESPONSE) == ()    # 같은 상태는 다시 취소 안 함
    assert guard.expired(9.9) == ()
    assert guard.expired(10.0) == (('forklift:a', 'forklift'),)
    assert not guard.resolve('forklift:a')


def test_inconsistency_only_when_controller_hold_and_supervisor_clear() -> None:
    assert SafetyGuard.inconsistency(_state(hold=True))
    assert not SafetyGuard.inconsistency(_state(SafetyMode.HOLD, hold=True))
    assert not SafetyGuard.inconsistency(_state())


# ---- 평가 #1: 재전송이 HOLD를 우회 -------------------------------------------------
def test_retried_work_command_is_blocked_after_stop_and_resent_later() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: any(isinstance(c, ForkliftCommand) for c in sent))
    pending = next(c for c in sent if isinstance(c, ForkliftCommand))
    core.stop(world.now, '시험 정지')
    core.tick(world.now)
    # 노드가 서버를 못 찾아 들고 있던 명령을 다시 보내려는 상황
    assert core.screen([pending], world.now) == []
    assert any('[guard] 차단 ForkliftCommand' in e for e in core.events)
    job = next(j for j in core.jobs.values() if j.assignment.key == pending.step.command)
    assert job.sent_key is None   # 안전해지면 코어가 다시 만든다


# ---- 평가 #3: 배정기 HOLD인데 감독기 CLEAR ----------------------------------------
def test_tank_observation_loss_stops_supervisor_and_blocks_work() -> None:
    """IBC 상태 토픽만 끊기면 배정기가 HOLD로 가고, 관문이 감독기도 정지시킨다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    after_loss: list = []
    for _ in range(40):
        deliver(core, world, world.advance(STEP_SEC))
        for s in world.stations():
            core.observe_station(s.station_id, s.stamp_sec, s.supply_flowing,
                                 s.pipe_connected, s.tank_id, s.volume_l)
        for r in world.robots():
            core.observe_robot(r.robot_id, r.stamp_sec, r.stopped, r.forks_raised)
        for command in core.tick(world.now):
            after_loss.append(command)
            deliver(core, world, [world.apply(command)])
    assert core.controller.state == RunState.HOLD
    assert core.supervisor.mode == SafetyMode.HOLD
    assert any('[guard] 안전예외' in e for e in core.events)
    # 관측이 끊긴 뒤 정지 요청 이후로는 정상 작업 명령이 하나도 나가지 않는다.
    first_stop = next(i for i, c in enumerate(after_loss)
                      if command_class(c) == CommandClass.SAFETY)
    assert [c for c in after_loss[first_stop:]
            if command_class(c) == CommandClass.WORK] == []


# ---- 평가 #7: 결과가 오지 않음 ----------------------------------------------------
def test_missing_forklift_result_times_out_cancels_and_stops() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    swallowed = None
    for _ in range(MAX_STEPS):
        deliver(core, world, world.advance(STEP_SEC))
        observe(core, world)
        for command in core.tick(world.now):
            sent.append(command)
            if swallowed is None and isinstance(command, ForkliftCommand):
                swallowed = command   # 장치가 결과를 끝내 보내지 않는 상황
                continue
            deliver(core, world, [world.apply(command)])
        if core.supervisor.mode == SafetyMode.HOLD:
            break
    assert swallowed is not None
    cancels = [c for c in sent if isinstance(c, CancelCommand)]
    assert cancels and cancels[0].command_id.startswith('forklift:')
    assert '결과 기한 초과' in cancels[0].reason
    assert core.supervisor.mode == SafetyMode.HOLD
    cycle(core, world, sent)   # 실패로 처리된 작업은 다음 주기에 배정기에도 반영된다
    assert core.controller.state == RunState.HOLD


# ---- 평가 #2(TM 쪽): 정지 전환 시 진행 중 동작 취소 --------------------------------
def test_leak_cancels_in_flight_fill_and_estop_cancels_valve() -> None:
    core, world = make_core('action')
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent, lambda: any(isinstance(c, CloseValveCommand) for c in sent))
    cancels = [c for c in sent if isinstance(c, CancelCommand)]
    assert any(c.command_id.startswith('facility:') and 'LEAK_RESPONSE' in c.reason
               for c in cancels)
    core.emergency_stop(world.now)
    commands = core.tick(world.now)
    assert any(isinstance(c, CancelCommand) and c.command_id.startswith('valve:')
               for c in commands)


# ---- 평가 #6: 비상정지 해제 ---------------------------------------------------------
def test_release_estop_goes_to_hold_then_reset_starts_new_run() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.emergency_stop(world.now)
    assert not core.release_estop(world.now)[0] or core.supervisor.mode == SafetyMode.HOLD
    run_until(core, world, sent, lambda: core.release_estop(world.now)[0])
    assert core.supervisor.mode == SafetyMode.HOLD
    run_until(core, world, sent, lambda: core.reset(world.now)[0])
    run_until(core, world, sent, lambda: core.run_id == 'flow-run-r1')


def test_release_estop_refused_when_not_in_estop() -> None:
    core, world = make_core()
    ok, message = core.release_estop(world.now)
    assert not ok and '비상정지 상태가 아닙니다' in message


# ---- 리셋: 해결되지 않은 유출 사건 ----------------------------------------------------
def test_reset_refused_while_spill_incident_is_open() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    core.stop(world.now, '누출 중 운영자 정지')
    for _ in range(40):
        cycle(core, world, sent)
    ok, message = core.reset(world.now)
    assert not ok and '해결되지 않은 유출 사건' in message


# ---- 평가: HOLD 뒤 같은 run 재개 -------------------------------------------------
def test_resume_after_stop_completes_same_run() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    core.stop(world.now, '시험 정지')
    assert core.supervisor.mode == SafetyMode.HOLD
    run_until(core, world, sent, lambda: core.resume(world.now)[0])
    assert core.supervisor.mode == SafetyMode.CLEAR
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)
    assert core.run_id == 'flow-run'
    assert all(world.facility.query_tank(t).volume_l == 900.0 for t in TANK_ORDER)


def test_resume_refused_outside_hold_and_with_open_incident() -> None:
    core, world = make_core()
    start(core, world)
    ok, message = core.resume(world.now)
    assert not ok and 'HOLD' in message
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    core.stop(world.now, '누출 중 정지')
    for _ in range(20):
        cycle(core, world, sent)
    ok, message = core.resume(world.now)
    assert not ok and '유출 사건' in message


# ---- 평가: 시작 유예(startup_grace_sec)와 관측 유효기간 ---------------------------
def _supervisor(now: float = 0.0) -> SafetySupervisor:
    return SafetySupervisor('grace-run', ('A',), ('master', 'lift'), 'lift', now,
                            observation_max_age_sec=2.0, cutoff_timeout_sec=5.0,
                            cutoff_max_attempts=3, step_timeout_sec=60.0,
                            stop_timeout_sec=5.0, startup_grace_sec=30.0)


def test_startup_grace_waits_for_first_observations_then_uses_max_age() -> None:
    supervisor = _supervisor()
    assert supervisor._communication_lost(20.0) is None        # 아직 첫 관측 전, 유예 안
    assert supervisor._communication_lost(31.0) is not None    # 유예가 지나면 단절
    supervisor = _supervisor()
    assert supervisor.observe_station('grace-run', 1.0, StationObservation('A', False, False))
    for robot_id in ('master', 'lift'):
        assert supervisor.observe_robot('grace-run', 1.0, RobotObservation(robot_id, True, False))
    assert supervisor._communication_lost(1.5) is None
    assert supervisor._communication_lost(10.0) is not None   # 모두 본 뒤에는 2초 유효기간


def test_core_uses_configured_lift_id_and_supervisor_timeouts() -> None:
    core, _ = make_core()
    assert FORKLIFT_ID == 'lift' and core.supervisor.forklift_id == 'lift'
    assert core.supervisor._stop_timeout_sec == core.config.stop_timeout_sec
    assert core.supervisor._startup_grace_sec == core.config.startup_grace_sec


# ---- 평가: 누출 → 비상정지 → 해제 뒤 교착 -----------------------------------------
def test_close_incident_unblocks_reset_after_leak_estop_release() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    ok, message = core.close_incident(world.now)
    assert not ok and 'HOLD' in message           # 누출 대응 중에는 정상 경로를 쓴다
    core.emergency_stop(world.now)
    run_until(core, world, sent, lambda: core.release_estop(world.now)[0])
    assert core.supervisor.mode == SafetyMode.HOLD
    assert not core.resume(world.now)[0]           # 예전 교착: 재개도
    assert not core.reset(world.now)[0]            # 리셋도 막힘
    ok, message = core.close_incident(world.now)
    assert not ok and '밸브' in message             # IBC 밸브 원인인데 폐쇄 미확인이면 못 닫음
    ok, message = core.confirm_valve_closed(world.now)
    assert ok, message
    ok, message = core.close_incident(world.now)
    assert ok, message
    assert core.supervisor.mode == SafetyMode.HOLD and core.tracker.open_incidents == ()
    ok, message = core.resume(world.now)
    assert not ok and '리셋' in message             # 닫은 실행은 재개하지 않는다
    run_until(core, world, sent, lambda: core.reset(world.now)[0])
    run_until(core, world, sent, lambda: core.run_id == 'flow-run-r1')
    assert not core._needs_reset


def test_close_incident_refused_without_incident() -> None:
    core, world = make_core()
    start(core, world)
    core.stop(world.now, '시험 정지')
    sent: list = []
    for _ in range(10):
        cycle(core, world, sent)
    ok, message = core.close_incident(world.now)
    assert not ok and '닫을 유출 사건이 없습니다' in message


# ---- 2차 평가 A: 정지 중 기한 이월 ---------------------------------------------------
def test_blocked_retry_then_resume_does_not_fake_timeout() -> None:
    """못 보낸 지게차 단계를 들고 있다가 정지·재개하면 새 기한으로 다시 보내야 한다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    held = None
    for _ in range(MAX_STEPS):
        deliver(core, world, world.advance(STEP_SEC))
        observe(core, world)
        for command in core.tick(world.now):
            if held is None and isinstance(command, ForkliftCommand):
                held = command          # 서버가 없어 장치에 닿지 않은 명령
                continue
            deliver(core, world, [world.apply(command)])
        if held is not None:
            break
    core.stop(world.now, '시험 정지')
    for _ in range(3):
        cycle(core, world, sent)
    assert core.screen([held], world.now) == []      # 노드 재전송이 관문에 막힘
    while world.now < 119.0:
        cycle(core, world, sent)
    assert core.resume(world.now)[0]
    for _ in range(60):
        cycle(core, world, sent)
    assert not any('결과 기한 초과' in e for e in core.events), core.events[-5:]
    assert core.supervisor.mode == SafetyMode.CLEAR


def test_long_stop_does_not_expire_controller_deadline() -> None:
    """배정기 명령 기한(300 s)은 정지 동안 멈춘다. 400 s 정지 뒤 재개해도 완료돼야 한다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    core.stop(world.now, '긴 정지')
    stop_at = world.now
    while world.now < stop_at + 400.0:
        cycle(core, world, sent)
    assert core.resume(world.now)[0]
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)


# ---- 2차 평가 B: 밸브 보고 오판 ------------------------------------------------------
def test_source_report_refused_outside_inspect_phase() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    incident = core.supervisor.incident_id
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
    assert not ok and 'ISOLATING' in message        # 예전: '반영됨'이라 답하고 버림
    ok, _ = core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)
    assert not ok
    run_until(core, world, sent,
              lambda: core.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE)
    assert not core.supervisor.ibc_valve_closed      # 보고 없이 저절로 닫히지 않음
    cycle(core, world, sent)
    # 3차 평가: 요청 직후(valve_report_min_delay_sec 전)의 보고는 밸브 폐쇄로 보지 않는다.
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
    assert not ok and '지나지 않았습니다' in message
    requested = core.supervisor.valve_requested_sec
    run_until(core, world, sent,
              lambda: world.now - requested >= core.config.valve_report_min_delay_sec)
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
    assert ok, message
    assert core.supervisor.ibc_valve_closed
    assert core.supervisor.leak_phase == LeakPhase.AWAIT_TOOL


def test_valve_report_refused_when_target_ibc_unknown() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent,
              lambda: core.supervisor.leak_phase == LeakPhase.INSPECT_SOURCE)
    core._valve_targets.clear()                     # IBC 위치를 몰라 대상을 못 정한 경우
    cycle(core, world, sent)
    ok, message = core.report_leak_step(
        world.now, LeakReportKind.SOURCE_RESOLVED, core.supervisor.incident_id)
    assert not ok and 'IBC' in message
    assert not core.supervisor.ibc_valve_closed


# ---- 2차 평가 H: IBC 관측 일시 끊김 ---------------------------------------------------
def test_resume_after_brief_tank_observation_loss() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    for _ in range(10):                              # IBC 상태만 5초 끊김
        deliver(core, world, world.advance(STEP_SEC))
        for s in world.stations():
            core.observe_station(s.station_id, s.stamp_sec, s.supply_flowing,
                                 s.pipe_connected, s.tank_id, s.volume_l)
        for r in world.robots():
            core.observe_robot(r.robot_id, r.stamp_sec, r.stopped, r.forks_raised)
        for command in core.tick(world.now):
            deliver(core, world, [world.apply(command)])
    assert core.controller.state == RunState.HOLD
    assert core.supervisor.mode == SafetyMode.HOLD
    run_until(core, world, sent, lambda: core.resume(world.now)[0])
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)


# ---- 2차 평가 F: Mock이 취소를 실제로 처리 -----------------------------------------
def test_mock_cancel_ends_forklift_step_with_failure() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: any(isinstance(c, ForkliftCommand) for c in sent))
    step = next(c for c in sent if isinstance(c, ForkliftCommand))
    pending = [p for p in world._pending if isinstance(p.command, ForkliftCommand)]
    if pending:   # 아직 진행 중이면 취소가 중단 결과(실패)로 끝나야 한다
        result = world.apply(CancelCommand(command_id(step), '시험 취소'))
        assert result is not None and result.success is False
        assert not [p for p in world._pending if isinstance(p.command, ForkliftCommand)]


def test_leak_cancel_stops_fill_in_mock() -> None:
    """누출 대응 전환 시 진행 중 주입 취소가 Mock에서 실제로 주입을 멈춘다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent, lambda: any(
        isinstance(c, CancelCommand) and c.command_id.startswith('facility:') for c in sent))
    volume = world.facility.query_tank('N_1').volume_l
    for _ in range(10):
        cycle(core, world, sent)
    assert world.facility.query_tank('N_1').volume_l == volume < 900.0


# ---- 2차 평가 G: 시뮬레이션 시간 되돌아감 ---------------------------------------------
def test_clock_rewind_rebuilds_run_without_open_incident() -> None:
    core, world = make_core()
    start(core, world)
    ok, run_id = core.restart_after_clock_reset(1.0)
    assert ok and run_id == 'flow-run-r1'
    assert core.controller.state == RunState.INITIALIZING


def test_clock_rewind_refused_with_open_incident() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    ok, _ = core.restart_after_clock_reset(1.0)
    assert not ok and core.run_id == 'flow-run'


# ---- 2차 평가 E: 밸브 확인 없이 사건 종료 금지 ----------------------------------------
def test_confirm_valve_refused_outside_hold() -> None:
    core, world = make_core()
    ok, message = core.confirm_valve_closed(world.now)
    assert not ok and 'HOLD' in message
