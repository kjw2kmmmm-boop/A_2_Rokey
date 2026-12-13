"""
5차 코드 평가(전문가·냉정함·비평가·동료)에서 나온 문제의 회귀 시험.

각 시험은 고치기 전 코드에서 실패해야 한다. 이름 앞 기호는 평가 보고서의 항목이다.
"""

from dataclasses import replace
from math import hypot

import pytest

from solvent.task_manager.normal_controller import RunState
from solvent.task_manager.normal_scheduler import TankObservation, TankPhase, WorkKind
from solvent.task_manager.safety_supervisor import ActionKind, LeakPhase, SafetyMode
from solvent.task_manager.task_config import load_task_config, parse_task_config
from solvent.task_manager.task_manager_core import (
    _ForkliftJob,
    LeakReportKind,
    SafetyRequest,
)
from solvent.vision.spill_tracker import AreaVerdict, Box, Detection, SpillTracker
from test_task_manager_flow import (
    CONFIG_DIR,
    cycle,
    make_core,
    run_until,
    SPILL,
    start,
)


def _carrying(core, kind: WorkKind):
    return next((job for job in core.jobs.values() if isinstance(job, _ForkliftJob)
                 and job.assignment.work.kind == kind and job.sequence.carrying), None)


def _point_box(x_m: float, y_m: float, half_m: float = 0.1) -> Box:
    return Box(x_m - half_m, y_m - half_m, x_m + half_m, y_m + half_m)


def _to_recovering(core, world, sent) -> None:
    def step() -> bool:
        incident = core.supervisor.incident_id
        phase = core.supervisor.leak_phase
        if phase == LeakPhase.INSPECT_SOURCE:
            core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)
        elif phase == LeakPhase.AWAIT_TOOL:
            core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)
        return core.supervisor.mode != SafetyMode.LEAK_RESPONSE
    run_until(core, world, sent, step)


def _stopped_hold(core, world, sent) -> None:
    core.stop(world.now, '시험 정지')
    run_until(core, world, sent, lambda: core.supervisor.safety_confirmed(world.now))


# ---- 비평가 C1: 감지 순간 연결 중이던 작업장의 주입이 복구 뒤 실패 ---------------------------
@pytest.mark.parametrize('leak_at_sec', [110.0, 295.0, 480.0])
def test_recovery_rewinds_fill_whose_pipe_was_rolled_back(leak_at_sec: float) -> None:
    """비평가가 재현한 유출 시각. 복구 승인 뒤 같은 실행이 끝까지 가야 한다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: world.now >= leak_at_sec)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    _to_recovering(core, world, sent)
    if core.supervisor.mode != SafetyMode.RECOVERING:
        pytest.skip(f'이 시각의 유출은 복구 대기까지 가지 않음: {core.supervisor.reason}')
    if core._carried_tanks():
        pytest.skip('운반 중 유출은 1차 범위에서 리셋으로 끝난다')
    run_until(core, world, sent, lambda: core.approve_recovery(world.now)[0])
    run_until(core, world, sent, lambda: core.controller.state in (
        RunState.COMPLETED, RunState.HOLD) or core.supervisor.mode == SafetyMode.HOLD)
    assert core.controller.state == RunState.COMPLETED, core.events[-6:]


# ---- 전문가 4-1, 냉정함 I2, 비평가 I-1: 놓인 IBC끼리 거리 차이가 작으면 단정하지 않음 ----------
def test_two_placed_tanks_at_similar_distance_are_ambiguous() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: sum(
        t.phase == TankPhase.RETURNED for t in world.tanks()) >= 2)
    returned = [t for t in world.tanks() if t.phase == TankPhase.RETURNED][:2]
    a, b = (core.slots[t.location] for t in returned)
    spill = _point_box((a.x_m + b.x_m) / 2, (a.y_m + b.y_m) / 2 - 0.3)
    assert core.report_detection(world.leak_detection('cctv-aisle', spill), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.mode == SafetyMode.HOLD)
    assert core.supervisor.incident_id not in core._valve_targets
    assert any('단정할 수 없음' in e or '모두 근처' in e for e in core.errors)


# ---- 냉정함 I1: 운반 경로 중간 유출 ----------------------------------------------------
def test_spill_in_middle_of_return_path_never_targets_other_tank() -> None:
    """운반 중 IBC는 경로 선분으로 본다. 다른 IBC를 대상으로 정하지 않는다(정하면 운반 IBC)."""
    core, world = make_core()
    start(core, world)
    sent: list = []

    def driving() -> bool:
        job = _carrying(core, WorkKind.RETURN)
        return job is not None and len(job.sequence.possible_locations) == 2 \
            and job.sequence.active_step is not None \
            and job.sequence.active_step.action == 'drive'
    run_until(core, world, sent, driving)
    job = _carrying(core, WorkKind.RETURN)
    start_slot, end_slot = job.sequence.possible_locations
    spill = _point_box((start_slot.x_m + end_slot.x_m) / 2, (start_slot.y_m + end_slot.y_m) / 2)
    assert core.report_detection(world.leak_detection('cctv-aisle', spill), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested
              or core.supervisor.mode == SafetyMode.HOLD)
    target = core._valve_targets.get(core.supervisor.incident_id)
    assert target in (None, job.assignment.work.tank_id)


def test_carried_tank_reported_at_slot_name_is_not_a_placed_candidate() -> None:
    """Isaac이 운반 중에도 칸 이름을 보내면 같은 IBC가 '놓인 IBC'로도 잡혀 모호해졌다(W02)."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying(core, WorkKind.RETURN) is not None)
    job = _carrying(core, WorkKind.RETURN)
    tank_id, source = job.assignment.work.tank_id, job.assignment.work.station
    assert core.observe_tank(world.now + 0.01, TankObservation(tank_id, source, TankPhase.FULL))
    here = core.slots[source]
    candidates = core._placed_candidates((here.x_m, here.y_m - 0.5), world.now + 0.01)
    assert tank_id not in [t for _, t in candidates]


# ---- 냉정함 I3: 밸브 잠금 실패면 그 사건의 확인을 지운다 -------------------------------------
def test_valve_failure_discards_confirmation() -> None:
    core, world = make_core('action')
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    run_until(core, world, sent, lambda: core.supervisor.valve_close_requested)
    incident = core.supervisor.incident_id
    core._valve_confirmed.add(incident)
    cycle(core, world, sent)
    core.on_close_valve_result(incident, False, world.now)
    assert incident not in core._valve_confirmed


# ---- 동료 I-1: 정지 중 누출 지속 보고는 운영자 호출 -----------------------------------------
def test_source_ongoing_during_hold_calls_operator() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    incident = core.supervisor.incident_id
    core.stop(world.now, '시험 정지')
    core.tick(world.now)
    ok, message = core.report_leak_step(world.now, LeakReportKind.SOURCE_ONGOING, incident)
    assert ok and '운영자' in message
    commands = core.tick(world.now)
    assert any(isinstance(c, SafetyRequest) and c.action.kind == ActionKind.REQUEST_OPERATOR
               and 'source_ongoing' in c.action.target for c in commands)
    assert any('누출 지속' in e for e in core.errors)


# ---- 비평가 I-2: 정지 중 감지된 유출이면 포크를 내린다 -------------------------------------
def test_leak_during_hold_lowers_raised_forks() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying(core, WorkKind.DELIVER) is not None)
    core.stop(world.now, '시험 정지')
    core.tick(world.now)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    commands = core.tick(world.now)
    assert any(isinstance(c, SafetyRequest) and c.action.kind == ActionKind.LOWER_FORKS
               for c in commands)


# ---- 전문가 3: 정지 중 감지 사건만 닫으면 이전 사건 ID를 지우지 않는다 -------------------------
def test_operator_close_keeps_previous_incident_id() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    core.supervisor.last_incident_id = 'earlier'
    _stopped_hold(core, world, sent)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    assert core.confirm_valve_closed(world.now)[0]
    assert core.close_incident(world.now)[0]
    assert core.supervisor.last_incident_id == 'earlier'


# ---- 동료 I-4: 운반 중 내려놓은 IBC를 상태의 복구 차단 이유로 보여 준다 -----------------------
def test_status_shows_dropped_tank_as_recovery_blocker() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: _carrying(core, WorkKind.RETURN) is not None)
    carried = core._carried_tanks()
    # 운반 IBC 근처 유출(운반 IBC가 대상이 되는 자리)
    here = _carrying(core, WorkKind.RETURN).sequence.possible_locations[-1]
    assert core.report_detection(
        world.leak_detection('cctv-aisle', _point_box(here.x_m, here.y_m - 0.5)), world.now)[0]
    _to_recovering(core, world, sent)
    if core.supervisor.mode != SafetyMode.RECOVERING:
        pytest.skip(f'복구 대기까지 가지 않음: {core.supervisor.reason}')
    assert carried[0] in core.status(world.now).recovery_blocker


# ---- 전문가 2: 닫힌 사건 event_id 기억에 기한 ---------------------------------------------
def test_closed_event_id_is_new_spill_after_memory_expires() -> None:
    tracker = SpillTracker('r', 'map', 5.0, closed_event_memory_sec=10.0)
    box = Box(1.0, 1.0, 1.2, 1.2)

    def detect(stamp: float):
        return tracker.report_detection(Detection('e1', 'cam', 'z', 'map', stamp, (box,)), stamp)
    first = detect(1.0).incident_id
    tracker.verify_area(first, 'map', 1.5, AreaVerdict.CLEAN, 1.5)
    assert tracker.close_incident(first)
    assert not detect(5.0).accepted                   # 기억 시간 안: 재발행으로 무시
    again = detect(20.0)
    assert again.accepted and again.is_new            # 기억 시간 뒤: 새 유출


def test_config_rejects_fill_target_above_tank_capacity() -> None:
    import yaml
    with open(CONFIG_DIR / 'task_manager.yaml', encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    data['task_manager']['ros__parameters']['target_fill_l'] = 1000.0
    with pytest.raises(ValueError):
        parse_task_config(data)


def test_recovery_plan_uses_configured_fill_target() -> None:
    config = replace(load_task_config(CONFIG_DIR / 'task_manager.yaml'), target_fill_l=800.0)
    core, _ = make_core()
    core.config = config
    core._build('flow-run', 0.0)
    assert core.supervisor._target_fill_l == 800.0


def test_carried_candidate_uses_path_segment() -> None:
    """경로 한가운데 유출이면 출발·도착 칸 둘 다 멀어도 운반 IBC가 후보다."""
    core, world = make_core()
    start(core, world)
    sent: list = []

    def driving() -> bool:
        job = _carrying(core, WorkKind.RETURN)
        return job is not None and len(job.sequence.possible_locations) == 2
    run_until(core, world, sent, driving)
    job = _carrying(core, WorkKind.RETURN)
    start_slot, end_slot = job.sequence.possible_locations
    middle = ((start_slot.x_m + end_slot.x_m) / 2, (start_slot.y_m + end_slot.y_m) / 2)
    half_m = hypot(start_slot.x_m - end_slot.x_m, start_slot.y_m - end_slot.y_m) / 2
    core.config = replace(core.config, valve_target_max_distance_m=min(half_m / 2, 3.0))
    assert [t for _, t in core._carried_candidates(middle)] == [job.assignment.work.tank_id]


def test_rewind_marks_finished_fill_done_when_pipe_was_rolled_back() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: any(
        type(j).__name__ == '_FillJob' for j in core.jobs.values()))
    job = next(j for j in core.jobs.values() if type(j).__name__ == '_FillJob')
    station = job.assignment.work.station
    job.index = 2                                    # 주입 끝, 배관 해제 단계
    core.stations[station] = replace(core.stations[station], pipe_connected=False)
    core._rewind_unplugged_fills(set())
    assert job.done
    job.index = 1                                    # 주입 전
    core._rewind_unplugged_fills(set())
    assert job.index == 0


def test_recovery_remaining_uses_configured_fill_target() -> None:
    core, world = make_core()
    core.config = replace(core.config, target_fill_l=600.0)
    core._build('flow-run', 0.0)
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    assert core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)[0]
    _to_recovering(core, world, sent)
    plans = core.supervisor.approve_recovery(world.now, True)
    plan = next(p for p in plans if p.station_id == 'A')
    assert plan.remaining_l <= 300.0
