"""
Task Manager 코어와 Mock 세계를 연결해 1차 시나리오를 실행한다.

ROS 노드가 하는 일(관측 전달 → tick → 명령 실행 → 결과 전달)을 같은 순서로 흉내 낸다.
노드는 이 흐름을 메시지로 바꾸기만 하므로, 여기서 통과하면 노드 로직의 대부분이 검증된다.
"""

from dataclasses import replace
from pathlib import Path
from typing import Optional

import pytest

from solvent.facility.mock_world import MockWorld
from solvent.task_manager.forklift_adapter import FACILITY_SLOTS_FILE, load_facility_slots
from solvent.task_manager.normal_controller import RunState
from solvent.task_manager.normal_scheduler import TANK_ORDER, TankObservation
from solvent.task_manager.safety_supervisor import ActionKind, LeakPhase, SafetyMode
from solvent.task_manager.task_config import load_task_config, TASK_CONFIG_FILE
from solvent.task_manager.task_manager_core import (
    _ForkliftJob,
    CloseValveCommand,
    FacilityCommand,
    FacilityOp,
    LeakReportKind,
    ResetCommand,
    SafetyRequest,
    TaskManagerCore,
)
from solvent.vision.spill_tracker import Box

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
STEP_SEC = 0.5
MAX_STEPS = 20000
SPILL = Box(10.6, 5.0, 11.0, 5.3)   # A 작업장(North_4, x=10.4) 앞 바닥


def make_core(valve_close_by: Optional[str] = None) -> tuple[TaskManagerCore, MockWorld]:
    config = load_task_config(CONFIG_DIR / TASK_CONFIG_FILE)
    if valve_close_by is not None:
        config = replace(config, valve_close_by=valve_close_by)
    slots = load_facility_slots(CONFIG_DIR / FACILITY_SLOTS_FILE)
    return TaskManagerCore('flow-run', config, slots, 0.0), MockWorld()


def observe(core: TaskManagerCore, world: MockWorld) -> None:
    for s in world.stations():
        core.observe_station(s.station_id, s.stamp_sec, s.supply_flowing, s.pipe_connected,
                             s.tank_id, s.volume_l)
    for t in world.tanks():
        core.observe_tank(t.stamp_sec, TankObservation(t.tank_id, t.location, t.phase))
    for r in world.robots():
        core.observe_robot(r.robot_id, r.stamp_sec, r.stopped, r.forks_raised)


def deliver(core: TaskManagerCore, world: MockWorld, results) -> None:
    for result in results:
        if result is None:
            continue
        if result.kind == 'forklift':
            core.on_forklift_result(result.key, result.success, world.now)
        elif result.kind == 'facility':
            core.on_facility_result(result.key, result.success, world.now)
        elif result.kind == 'close_valve':
            core.on_close_valve_result(result.incident_id, result.success, world.now)
        elif result.kind == 'clean':
            assert core.report_leak_step(
                world.now, LeakReportKind.CLEAN_RESULT, result.incident_id, result.attempt,
                result.verdict, world.now, remaining=result.remaining)[0]


def cycle(core: TaskManagerCore, world: MockWorld, sent: list) -> None:
    """노드 한 주기: 시간 진행 → 결과·관측 전달 → tick → 명령 실행."""
    deliver(core, world, world.advance(STEP_SEC))
    observe(core, world)
    for command in core.tick(world.now):
        sent.append(command)
        deliver(core, world, [world.apply(command)])


def start(core: TaskManagerCore, world: MockWorld) -> None:
    observe(core, world)
    ok, message = core.start(world.now)
    assert ok, message


def test_core_runs_six_tanks_to_completion() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    for _ in range(MAX_STEPS):
        cycle(core, world, sent)
        if core.controller.state == RunState.COMPLETED:
            break
    assert core.controller.state == RunState.COMPLETED, core.events[-5:]
    assert all(world.facility.query_tank(t).volume_l == 900.0 for t in TANK_ORDER)
    assert all(world.facility.query_tank(t).location_id == t for t in TANK_ORDER)
    assert world.operator_alarms == []


@pytest.mark.parametrize('valve_close_by', ['robot_report', 'action'])
def test_core_leak_close_valve_clean_and_resume(valve_close_by: str) -> None:
    """A 주입 중 유출에서 배관을 유지하고 승인 후 잔량 재주입과 정상 해체를 확인한다."""
    core, world = make_core(valve_close_by)
    start(core, world)
    sent: list = []
    leaked = recovered = False
    leak_commands_start = 0
    reported: set[LeakPhase] = set()
    for _ in range(MAX_STEPS):
        cycle(core, world, sent)
        station_a = world.facility.query_station('A')
        if not leaked and station_a.volume_l and station_a.volume_l >= 300.0:
            ok, _ = core.report_detection(world.leak_detection('cctv-ne-1', SPILL), world.now)
            assert ok and core.supervisor.mode == SafetyMode.LEAK_RESPONSE
            leak_commands_start = len(sent)
            leaked = True
        incident = core.supervisor.incident_id
        phase = core.supervisor.leak_phase
        # 로봇 담당이 보낼 보고를 흉내 낸다: 누출원 확인, 툴 준비.
        # 받지 않은 보고(accepted=False)는 로봇처럼 다음 주기에 다시 보낸다.
        if phase == LeakPhase.INSPECT_SOURCE and phase not in reported:
            if core.report_leak_step(world.now, LeakReportKind.SOURCE_RESOLVED, incident)[0]:
                reported.add(phase)
        if phase == LeakPhase.AWAIT_TOOL and phase not in reported:
            if core.report_leak_step(world.now, LeakReportKind.TOOL_READY, incident)[0]:
                reported.add(phase)
        if core.supervisor.mode == SafetyMode.RECOVERING and not recovered:
            assert station_a.tank_id == 'N_1'
            assert not any(isinstance(command, FacilityCommand)
                           for command in sent[leak_commands_start:])
            ok, message = core.approve_recovery(world.now)
            if ok:
                recovered = True
        if core.controller.state in (RunState.COMPLETED, RunState.HOLD):
            break
    assert leaked and recovered, core.events[-8:]
    assert core.controller.state == RunState.COMPLETED, core.events[-8:]
    valves = [c for c in sent if isinstance(c, CloseValveCommand)]
    if valve_close_by == 'action':
        assert len(valves) == 1 and valves[0].valve_id == 'IBC_North_1_Outlet'
    else:
        # 1차: 액션 없이 마스터 로봇에게 갈 IBC만 알리고, 누출원 해결 보고로 폐쇄를 반영한다.
        assert valves == []
    requests = [c.action.target for c in sent if isinstance(c, SafetyRequest)
                and c.action.kind == ActionKind.CLOSE_IBC_VALVE]
    assert requests == ['N_1']
    assert [command.operation for command in sent
            if isinstance(command, FacilityCommand) and command.tank_id == 'N_1'] == [
                FacilityOp.CONNECT, FacilityOp.FILL, FacilityOp.FILL, FacilityOp.DISCONNECT,
            ]
    assert all(world.facility.query_tank(t).volume_l == 900.0 for t in TANK_ORDER)
    assert world.operator_alarms == []
    assert any('청소 1회차 REMAIN' in e for e in core.events)
    assert any('청소 2회차 CLEAN' in e for e in core.events)
    history = core.take_history_events()
    incident_events = [event for event in history if 'incident_id' in event]
    assert [event['kind'] for event in incident_events] == [
        'leak_detected', 'leak_stage', 'leak_stage', 'leak_stage', 'leak_finished',
    ]
    assert [event['stage'] for event in incident_events if event['kind'] == 'leak_stage'] == [
        'clean_1_remain', 'clean_2_clean', 'recovery_approved',
    ]
    assert len({event['incident_id'] for event in incident_events}) == 1
    assert incident_events[-1]['result'] == 'success'
    task_starts = {event['task_id'] for event in history if event['kind'] == 'task_started'}
    task_finishes = {event['task_id'] for event in history if event['kind'] == 'task_finished'}
    assert task_starts and task_starts == task_finishes


def test_start_is_refused_without_tank_observations() -> None:
    core, world = make_core()
    ok, message = core.start(world.now)
    assert not ok and '시작' in message


# ---- RESETTING ------------------------------------------------------------------
def run_until(core: TaskManagerCore, world: MockWorld, sent: list, done, apply=True) -> None:
    for _ in range(MAX_STEPS):
        if apply:
            cycle(core, world, sent)
        else:
            # 시설이 초기화 요청을 처리하지 않는 경우를 흉내 낸다.
            deliver(core, world, world.advance(STEP_SEC))
            observe(core, world)
            for command in core.tick(world.now):
                sent.append(command)
                if not isinstance(command, ResetCommand):
                    deliver(core, world, [world.apply(command)])
        if done():
            return
    raise AssertionError(core.events[-8:])


def test_reset_after_completion_starts_new_run_with_initial_conditions() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)

    ok, message = core.reset(world.now)
    assert ok, message
    assert core.status(world.now).run_state == 'RESETTING'
    run_until(core, world, sent, lambda: core.run_id != 'flow-run')

    assert core.run_id == 'flow-run-r1'
    assert core.controller.state == RunState.INITIALIZING
    assert sum(isinstance(c, ResetCommand) for c in sent) == 1
    assert all(world.facility.query_tank(t).volume_l == 0.0 for t in TANK_ORDER)
    # 같은 초기 조건에서 두 번째 실행이 끝까지 간다.
    start(core, world)
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)
    assert any('리셋 완료 → 새 실행 flow-run-r1' in e for e in core.events)


def test_reset_is_refused_while_running() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: bool(core.jobs))
    ok, message = core.reset(world.now)
    assert not ok and '실행 중' in message


def test_reset_from_hold_returns_scattered_tanks() -> None:
    """작업 중 정지(HOLD) → 정지 확인 → 리셋 → IBC가 원위치·빈 상태로 돌아온 뒤 새 실행."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent,
              lambda: (world.facility.query_station('A').volume_l or 0.0) >= 300.0)
    core.stop(world.now, '시험 정지')
    run_until(core, world, sent, lambda: core.reset(world.now)[0])
    run_until(core, world, sent, lambda: core.run_id == 'flow-run-r1')
    assert core.supervisor.mode == SafetyMode.CLEAR
    start(core, world)


def test_reset_times_out_to_hold_when_facility_does_not_reset() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)
    assert core.reset(world.now)[0]
    run_until(core, world, sent, lambda: core.status(world.now).run_state != 'RESETTING',
              apply=False)
    assert core.run_id == 'flow-run'
    assert core.supervisor.mode == SafetyMode.HOLD
    assert any('리셋 실패' in e for e in core.events)


def test_leak_during_reset_aborts_reset() -> None:
    core, world = make_core()
    start(core, world)
    sent: list = []
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)
    assert core.reset(world.now)[0]
    assert core.report_detection(world.leak_detection('cctv-ne-9', SPILL), world.now)[0]
    core.tick(world.now)
    assert core.status(world.now).run_state != 'RESETTING'
    assert core.supervisor.mode == SafetyMode.LEAK_RESPONSE
    assert any('리셋 중단' in e for e in core.events)


def test_reset_after_stop_right_after_forklift_step_success() -> None:
    """지게차 단계 성공 직후(다음 단계 전송 전) 정지해도 리셋이 '결과 대기'로 막히지 않는다."""
    core, world = make_core()
    start(core, world)
    sent: list = []
    for _ in range(MAX_STEPS):
        # ROS에서는 결과 콜백과 다음 tick 사이에 정지 요청이 들어올 수 있다.
        deliver(core, world, world.advance(STEP_SEC))
        observe(core, world)
        if any(isinstance(job, _ForkliftJob) and job.sent_key is not None
               and not job.awaiting for job in core.jobs.values()):
            break
        for command in core.tick(world.now):
            deliver(core, world, [world.apply(command)])
    else:
        raise AssertionError('지게차 단계 성공 직후 상태를 만들지 못함')
    core.stop(world.now, '시험 정지')
    run_until(core, world, sent, lambda: core.reset(world.now)[0])
    run_until(core, world, sent, lambda: core.run_id == 'flow-run-r1')
