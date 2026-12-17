"""
8기 정상 운영과 이력 저장을 기존 Mock 시험 하네스로 검증한다.

기본 시험(test_eight_distinct..., test_overlap..., test_memory_history...,
test_single_trial..., test_mock_fill..., test_failed..., test_old_and_...)은
기존 하네스(test_task_manager_flow)를 그대로 쓴다. 이후 통합 검증에서 추가된
정정은 아래에 별도 시험으로 붙였다.

정정 반영(2026-12-15):
- 17.0s 병행 명령을 정확히 기록한다: N_2 저장 칸 접근 시작(s0-drive, 자기 칸
  N_2로)과 A 배관 연결 시작(s0-connect)이 같은 tick에 나가고, 둘 다 N_1 포크
  인출 결과(16.5s) 뒤다. N_2의 B 이동은 그 뒤 단계다.
- 작업장 공급 밸브와 IBC 상부 밸브를 구분한다. MockWorld가 노출하는 밸브는
  작업장 공급 밸브고, IBC 상부 입구 밸브 개방·폐쇄 확인 신호와 지게차
  '확정 이탈' 피드백은 Mock에 없으므로 검증하지 않고 미구현으로 둔다.
- 결과 누락(기한 초과 취소)과 진행 중 관측 단절(정지→재개) 회귀를 추가한다.
- 좌표 설정의 여덟 저장 칸과 A/B 작업장 배선을 확인한다(6기 시절 xfail 해제).
"""

from contextlib import closing
from dataclasses import replace
from pathlib import Path
import sqlite3

import pytest

from solvent.facility.mock_facility import (
    FILL_ACTIVE,
    VALVE_CLOSED,
    VALVE_OPEN,
)
from solvent.facility.mock_world import MockTiming, MockWorld
from solvent.history.history_store import (
    CODE_CONFLICT,
    CODE_DUPLICATE,
    CODE_NOT_FOUND,
    CODE_RECORDED,
    handle_history_request,
    HistoryQuery,
    HistoryStore,
)
from solvent.task_manager.command_contract import CommandKey
from solvent.task_manager.forklift_adapter import (
    FACILITY_SLOTS_FILE,
    load_facility_slots,
)
from solvent.task_manager.normal_controller import RunState
from solvent.task_manager.normal_scheduler import (
    STATIONS,
    TANK_ORDER,
    TankObservation,
    TankPhase,
)
from solvent.task_manager.reservations import (
    ReservationConflictError, Resource, ResourceKind,
)
from solvent.task_manager.safety_supervisor import SafetyMode
from solvent.task_manager.task_config import load_task_config, TASK_CONFIG_FILE
from solvent.task_manager.task_manager_core import (
    CancelCommand,
    command_id,
    FacilityCommand,
    FacilityOp,
    ForkliftCommand,
    TaskManagerCore,
)
from solvent.task_manager.zone_gate import (
    Box as ZoneBox, Occupancy, Request, Sample, claim_next, occupancy,
)
from test_task_manager_flow import (
    cycle,
    deliver,
    make_core,
    MAX_STEPS,
    observe,
    run_until,
    start,
    STEP_SEC,
)

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
IBC_IDS = ('N_1', 'N_2', 'N_3', 'N_4', 'S_1', 'S_2', 'S_3', 'S_4')
# 지게차 배정 1건의 단계 순서(forklift_adapter.steps_for_assignment).
STEP_ACTIONS = ('drive', 'align_pickup', 'insert_forks', 'lift', 'drive',
                'align_dropoff', 'lower', 'withdraw_forks')


def test_eight_distinct_fresh_observations_required() -> None:
    """누락·중복·오래된 관측이 준비 조건을 채울 수 없는지 확인한다."""
    core, world = make_core()
    tanks = world.tanks()
    assert tuple(tank.tank_id for tank in tanks) == IBC_IDS
    assert {station.station_id for station in world.stations()} == {'A', 'B'}
    for tank in tanks[:-1]:
        observation = TankObservation(tank.tank_id, tank.location, tank.phase)
        assert core.observe_tank(world.now, observation)
        assert not core.observe_tank(world.now, observation)
    assert not core.controller.prepare(world.now, True)
    observe(core, world)
    stale_time = world.now + core.config.observation_max_age_sec + 1
    assert not core.controller.prepare(stale_time, True)
    assert core.controller.prepare(world.now, True)


def test_overlap_and_eight_returns() -> None:
    """N_1 인출 완료 뒤 두 명령이 겹치며 8기가 각각 복귀하는지 확인한다."""
    core, world = make_core()
    start(core, world)
    deliveries = []
    withdrawal = None
    overlap = None
    n2_station = None
    for _ in range(MAX_STEPS):
        sent = []
        cycle(core, world, sent)
        commands = [command for command in sent if isinstance(command, ForkliftCommand)]
        for command in commands:
            step = command.step
            tank_id = step.command.task_id
            if step.action == 'drive' and step.step_key.command_id.endswith('/s0-drive'):
                if step.target == tank_id:
                    deliveries.append(tank_id)
            if tank_id == 'N_1' and step.action == 'withdraw_forks' and withdrawal is None:
                withdrawal = world.now
            if tank_id == 'N_2' and step.action == 'align_dropoff' and n2_station is None:
                n2_station = step.target
        if overlap is None:
            connects = [
                command for command in sent
                if isinstance(command, FacilityCommand)
                and command.operation == FacilityOp.CONNECT
                and command.tank_id == 'N_1'
                and command.station_id == 'A'
            ]
            if connects:
                n2 = next(command for command in commands if command.step.command.task_id == 'N_2')
                assert withdrawal is not None and world.now > withdrawal
                tank = world.facility.query_tank('N_1')
                assert tank.location_id == 'A'
                overlap = (world.now, n2.step.step_key.command_id, connects[0].key.command_id)
        if core.controller.state == RunState.COMPLETED:
            break
    assert overlap is not None
    assert n2_station == 'B'
    assert tuple(deliveries) == IBC_IDS
    assert core.controller.state == RunState.COMPLETED
    for tank_id in IBC_IDS:
        tank = world.facility.query_tank(tank_id)
        assert (tank.location_id, tank.volume_l) == (tank_id, 900.0)
    print(f'mock_sec={overlap[0]:.1f} N_2={overlap[1]} A_connect={overlap[2]}')


def test_stage5_mock_n2_delivery_and_n3_reassignment() -> None:
    """모의 B 반입, A 정상 해체와 N_1 복귀 뒤 A 재배정을 확인한다."""
    core, world = make_core()
    start(core, world)
    sent_times: list = []
    result_time: dict = {}

    def n3_heads_to_a() -> bool:
        return any(step.action == 'drive' and step.target == 'A'
                   for step in _steps_of((command for _, command in sent_times), 'N_3'))

    _run_timed_until(core, world, sent_times, result_time, n3_heads_to_a)
    commands = [command for _, command in sent_times]
    n1 = [c for c in commands if isinstance(c, FacilityCommand) and c.tank_id == 'N_1']
    assert [c.operation for c in n1] == [
        FacilityOp.CONNECT, FacilityOp.FILL, FacilityOp.DISCONNECT,
    ]
    assert all(c.station_id == 'A' and result_time[command_id(c)][1] for c in n1)
    n2_drop = next(step for step in _steps_of(commands, 'N_2')
                   if step.action == 'withdraw_forks' and step.target == 'B')
    assert result_time[_step_identifier(n2_drop)][1]
    returned = world.facility.query_tank('N_1')
    assert (returned.location_id, returned.volume_l) == ('N_1', 900.0)


def test_stage6_zone_gate_short_mock() -> None:
    """TM 명령과 실제 예약 장부를 쓰고, 경로와 외곽 관측은 모의로 주입한다."""
    core, world = make_core()
    assert tuple(tank.tank_id for tank in world.tanks()) == IBC_IDS
    start(core, world)
    book = core.controller._reservations
    turn_resource = Resource(ResourceKind.ZONE, 'shared-turn')
    turn = ZoneBox(10.4, 3.5, 1.4, 1.4)
    # 모의 직교 경로 전체의 연속 포락. 각 끝에는 회전·정지 여유를 포함한다.
    # 실제 씬 충돌체, Nav2 경로나 제동 거리에서 얻은 값은 아니다.
    swept = (ZoneBox(4.8, 4.75, 1.4, 3.9), ZoneBox(7.6, 3.5, 7.0, 1.4),
             ZoneBox(10.4, 2.25, 1.4, 3.9))
    station_a = ZoneBox(10.4, 6, 1.4, 1.4)
    sent_times, result_time = [], {}
    transfer = {}

    def clear(zone, sample, key):
        return occupancy(zone, sample, expected_key=key, now=world.now,
                         age_sec=0.5, gap_m=0.1) is Occupancy.CLEAR

    def authorize(command):
        if not isinstance(command, ForkliftCommand):
            return True
        step = command.step
        if (step.command.task_id, step.action, step.target) != ('N_2', 'drive', 'B'):
            return True
        lift = f'{_step_identifier(step)}/plan-v2'
        master = f'{step.step_key.run_id}/master/A/plan-v2'
        allowed = core.supervisor.dispatch_allowed(world.now)
        blocked = Sample(master, world.now, 'map', (ZoneBox(10.4, 3.5, 1, 1),), True)
        free = Sample(master, world.now, 'map', (ZoneBox(11.8, 6, 1, 1),), True)

        def lift_request(sample):
            return Request(lift, ('shared-turn',), all(clear(segment, sample, master)
                                                       for segment in swept))

        if not transfer:
            # 작업장 이탈과 전체 이동 경로의 분리는 독립 판정이다.
            assert clear(station_a, blocked, master)
            assert not lift_request(blocked).path_clear
            assert claim_next(book, master=None, lift=lift_request(blocked),
                              normal_enabled=allowed) == ()
            transfer.update(command=command, lift=lift, master=master, old=free)
            return False
        return True

    def admit_transfer():
        command = transfer['command']
        lift, master = transfer['lift'], transfer['master']
        free = Sample(master, world.now, 'map', (ZoneBox(11.8, 6, 1, 1),), True)
        for sample in (transfer['old'], replace(free, key=master.replace('v2', 'v1')),
                       replace(free, complete=False)):
            assert not all(clear(segment, sample, master) for segment in swept)
        assert all(clear(segment, free, master) for segment in swept)
        # 두 요청의 경로와 정지 여유는 이 모의 배치에서 동시에 확인된다.
        master_swept = ZoneBox(10.4, 4.75, 1.4, 3.9)
        waiting_lift = Sample(lift, world.now, 'map',
                              (ZoneBox(4.8, 6, 1, 0.7), ZoneBox(4.8, 5.7, 0.8, 0.5),
                               ZoneBox(4.8, 5.6, 0.9, 0.7)), True)
        master_request = Request(master, ('shared-turn',),
                                 clear(master_swept, waiting_lift, lift))
        lift_request = Request(lift, ('shared-turn',),
                               all(clear(segment, free, master) for segment in swept))
        allowed = core.supervisor.dispatch_allowed(world.now)
        assert allowed
        assert claim_next(book, master=master_request, lift=lift_request,
                          normal_enabled=False) == ()
        assert claim_next(book, master=master_request, lift=lift_request,
                          normal_enabled=allowed) == (master,)
        assert world.facility.query_tank('N_2').location_id != 'B'
        # 마스터의 모의 이탈 후 본인 반환. 이후 실행은 별도로 모의 장치에 전달한다.
        assert clear(turn, free, master)
        assert book.release(master, [turn_resource]) == (turn_resource,)
        assert claim_next(book, master=None, lift=lift_request,
                          normal_enabled=allowed) == (lift,)
        assert world.facility.query_tank('N_2').location_id != 'B'
        deliver(core, world, [world.apply(command)])

    def release_transfer():
        lift, master = transfer['lift'], transfer['master']
        assert book.snapshot()[turn_resource] == lift
        assert claim_next(book, master=Request(master, ('shared-turn',), True),
                          lift=Request(lift, ('shared-turn',), True),
                          normal_enabled=True) == ()
        assert book.snapshot()[turn_resource] == lift
        # 차체가 빠져도 포크나 적재물이 남으면 반환할 수 없다.
        chassis = ZoneBox(10.4, 5.5, 0.8, 0.5)
        inside = ZoneBox(10.4, 3.5, 0.8, 0.5)
        outside = ZoneBox(10.4, 5.2, 0.6, 0.4)
        for parts in ((chassis, inside, outside), (chassis, outside, inside)):
            assert not clear(turn, Sample(lift, world.now, 'map', parts, True), lift)
        assert next(robot for robot in world.robots() if robot.robot_id == 'lift').stopped
        assert clear(turn, Sample(lift, world.now, 'map', (chassis, outside, outside), True), lift)
        with pytest.raises(ReservationConflictError):
            book.release(master, [turn_resource])
        assert book.release(lift, [turn_resource]) == (turn_resource,)

    released = False
    for _ in range(MAX_STEPS):
        timed_cycle(core, world, sent_times, result_time, authorize=authorize)
        if transfer and 'admitted' not in transfer and world.now - transfer['old'].stamp > 0.5:
            assert world.facility.query_tank('N_2').location_id != 'B'
            admit_transfer()
            transfer['admitted'] = world.now
        commands = [command for _, command in sent_times]
        if not released and any(step.action == 'withdraw_forks' and step.target == 'B'
                                and result_time.get(_step_identifier(step), (0, False))[1]
                                for step in _steps_of(commands, 'N_2')):
            assert world.facility.query_tank('N_2').location_id == 'B'
            release_transfer()
            released = True
        if any(step.action == 'drive' and step.target == 'A'
               for step in _steps_of(commands, 'N_3')):
            break
    else:
        pytest.fail('N_3의 A 재배정이 나오지 않았습니다.')
    assert released and turn_resource not in book.snapshot()
    n1_ops = [c for c in commands if isinstance(c, FacilityCommand) and c.tank_id == 'N_1']
    assert [c.operation for c in n1_ops] == [FacilityOp.CONNECT, FacilityOp.FILL,
                                             FacilityOp.DISCONNECT]
    assert all(c.station_id == 'A' and result_time[command_id(c)][1] for c in n1_ops)
    n2_approach = next(step for step in _steps_of(commands, 'N_2')
                       if step.action == 'drive' and step.target == 'N_2')
    approach_time = next(stamp for stamp, command in sent_times
                         if isinstance(command, ForkliftCommand) and command.step == n2_approach)
    connect_time = next(stamp for stamp, command in sent_times if command == n1_ops[0])
    n1_drop = next(step for step in _steps_of(commands, 'N_1')
                   if step.action == 'withdraw_forks' and step.target == 'A')
    drop_time, dropped = result_time[_step_identifier(n1_drop)]
    assert dropped and drop_time < approach_time == connect_time < transfer['admitted']
    returned = world.facility.query_tank('N_1')
    assert (returned.location_id, returned.volume_l) == ('N_1', 900.0)


def test_memory_history_stores_and_deduplicates_eight_ibcs() -> None:
    """8기별 작업·누출 이력 저장, 조회, 중복 처리를 확인한다."""
    started = '2026-12-15T00:00:00Z'
    ended = '2026-12-15T00:00:10Z'
    later = '2026-12-15T00:00:20Z'
    with closing(sqlite3.connect(':memory:')) as connection:
        store = HistoryStore(connection)
        store.apply_schema()
        for tank_id in IBC_IDS:
            task = (tank_id, 'work', started, ended, 'success')
            leak = (tank_id, tank_id, started, ended, 'success')
            assert store.record_task(*task).code == CODE_RECORDED
            assert store.record_leak_event(*leak).code == CODE_RECORDED
            assert store.record_task(*task).code == CODE_DUPLICATE
            assert store.record_leak_event(*leak).code == CODE_DUPLICATE
            assert len(store.query_history(HistoryQuery(zone=tank_id))) == 1
        assert len(store.query_history(HistoryQuery())) == 16
        # 같은 ID에 다른 내용은 충돌로 거부한다.
        conflict = store.record_task('N_1', 'work', started, ended, 'failed',
                                     'CANCELED')
        assert (conflict.success, conflict.code) == (False, CODE_CONFLICT)
        conflict = store.record_leak_event('N_1', 'N_2', started, ended, 'success')
        assert (conflict.success, conflict.code) == (False, CODE_CONFLICT)
        # 열린 중단 기록이 없는 재개는 미발견으로 거절된다.
        missing = store.record_task_resume('N_1', 'N_1', later)
        assert (missing.success, missing.code) == (False, CODE_NOT_FOUND)
        # 화면 조회 요청도 같은 형식으로 답한다.
        response = handle_history_request(store, {'zone': 'N_1'})
        assert response['success'] and len(response['records']) == 1


def test_single_trial_stops_after_n1_delivery() -> None:
    """단건 시험에서는 N_1 하역 뒤 시설 작업이나 후속 이동을 배정하지 않는다."""
    normal, world = make_core()
    core = TaskManagerCore('trial', normal.config, normal.slots, 0.0,
                           n1_delivery_trial=True)
    start(core, world)
    sent = []
    for _ in range(MAX_STEPS):
        cycle(core, world, sent)
        if core.controller.state == RunState.COMPLETED:
            break
    assert core.controller.state == RunState.COMPLETED
    assert not any(isinstance(command, FacilityCommand) for command in sent)
    steps = [command.step for command in sent if isinstance(command, ForkliftCommand)]
    assert {step.command.task_id for step in steps} == {'N_1'}
    assert (steps[-1].action, steps[-1].target) == ('withdraw_forks', 'A')
    tank = world.facility.query_tank('N_1')
    assert (tank.location_id, tank.volume_l) == ('A', 0.0)


def test_mock_fill_waits_for_connection_and_keeps_exclusive_master() -> None:
    """배관 연결 전 공급이 닫혀 있으며 주입 중 마스터 예약은 한 건인지 확인한다."""
    core, world = make_core()
    start(core, world)
    connect_time = None
    for _ in range(MAX_STEPS):
        sent = []
        cycle(core, world, sent)
        for command in sent:
            if not isinstance(command, FacilityCommand) or command.station_id != 'A':
                continue
            station = world.facility.query_station('A')
            if command.operation == FacilityOp.CONNECT:
                connect_time = world.now
                assert station.valve_state == VALVE_CLOSED
                assert not next(view for view in world.stations()
                                if view.station_id == 'A').pipe_connected
            elif command.operation == FacilityOp.FILL:
                assert connect_time is not None and world.now > connect_time
                assert next(view for view in world.stations()
                            if view.station_id == 'A').pipe_connected
                reservations = core.controller._reservations.snapshot()
                master = Resource(ResourceKind.ROBOT, 'master')
                assert reservations[master] == reservations[Resource(ResourceKind.STATION, 'A')]
                assert reservations[master] == reservations[Resource(ResourceKind.IBC, 'N_1')]
                return
    raise AssertionError('A 주입 명령을 관측하지 못했습니다.')


def test_failed_forklift_result_requires_reset_before_new_run() -> None:
    """지게차 실패 응답 이후 재개가 차단되고 리셋한 실행은 완주한다."""
    core, world = make_core()
    start(core, world)
    sent = []
    cycle(core, world, sent)
    drive = next(command for command in sent if isinstance(command, ForkliftCommand))
    assert core.on_forklift_result(drive.step.step_key, False, world.now)
    run_until(core, world, sent, lambda: core.controller.state == RunState.HOLD)
    assert not core.resume(world.now)[0]

    previous_run = core.run_id
    run_until(core, world, sent, lambda: core.supervisor.safety_confirmed(world.now))
    assert core.reset(world.now)[0]
    run_until(core, world, sent, lambda: core.run_id != previous_run)
    start(core, world)
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)
    assert all(world.facility.query_tank(tank_id).volume_l == 900.0 for tank_id in IBC_IDS)


def test_old_and_foreign_results_do_not_complete_the_active_step() -> None:
    """이미 끝난 단계와 다른 실행의 응답은 무시되고 정상 작업은 완주한다."""
    core, world = make_core()
    start(core, world)
    sent = []
    run_until(core, world, sent, lambda: sum(
        isinstance(command, ForkliftCommand) for command in sent) >= 3)
    first = next(command for command in sent if isinstance(command, ForkliftCommand))
    assert not core.on_forklift_result(first.step.step_key, True, world.now)
    foreign_key = CommandKey('other-run', 'N_1', '9/a1/s0-drive')
    assert not core.on_forklift_result(foreign_key, True, world.now)
    assert not core.on_facility_result(foreign_key, True, world.now)
    run_until(core, world, sent, lambda: core.controller.state == RunState.COMPLETED)


# ---- 이하 통합 정정 시험 (2026-12-15) -----------------------------------------
def _result_identifier(result) -> str:
    """장치 결과의 추적 ID. forklift/facility 결과가 아니면 빈 문자열."""
    key = getattr(result, 'key', None)
    if result is not None and result.kind in ('forklift', 'facility') \
            and key is not None:
        return f'{result.kind}:{key.run_id}/{key.task_id}/{key.command_id}'
    return ''


def timed_tick(core, world, sent_times: list, result_time: dict, *, authorize=None) -> None:
    """시계를 진행하지 않고 tick을 호출해 명령과 즉시 결과의 시각을 기록한다."""
    for command in core.tick(world.now):
        sent_times.append((world.now, command))
        if authorize is not None and not authorize(command):
            continue
        apply_result = world.apply(command)
        identifier = _result_identifier(apply_result)
        if identifier:
            result_time.setdefault(identifier, (world.now, apply_result.success))
        deliver(core, world, [apply_result])


def timed_cycle(core, world, sent_times: list, result_time: dict, *, authorize=None) -> None:
    """test_task_manager_flow.cycle과 같은 주기를 돌리고 시각을 기록한다."""
    results = world.advance(STEP_SEC)
    for result in results:
        identifier = _result_identifier(result)
        if identifier:
            result_time.setdefault(identifier, (world.now, result.success))
    deliver(core, world, results)
    observe(core, world)
    timed_tick(core, world, sent_times, result_time, authorize=authorize)


def _run_timed_until(core, world, sent_times: list, result_time: dict,
                     done) -> None:
    """조건을 만족할 때까지 기록 주기를 반복한다. 기한을 넘으면 실패한다."""
    for _ in range(MAX_STEPS):
        if done():
            return
        timed_cycle(core, world, sent_times, result_time)
    raise AssertionError('기한 내에 조건을 만족하지 못했습니다: '
                         + ' / '.join(core.events[-8:]))


def _steps_of(sent_commands, tank_id: str) -> list:
    """보낸 명령에서 특정 IBC의 지게차 단계를 보낸 순서대로 모은다."""
    return [command.step for command in sent_commands
            if isinstance(command, ForkliftCommand)
            and command.step.command.task_id == tank_id]


def _facility_of(sent_commands, operation: FacilityOp, tank_id: str):
    """보낸 명령에서 (IBC, 작업 종류) 시설 작업을 찾는다. 없으면 None."""
    for command in sent_commands:
        if (isinstance(command, FacilityCommand)
                and command.operation == operation and command.tank_id == tank_id):
            return command
    return None


def _step_identifier(step) -> str:
    """지게차 단계의 결과 추적 ID(command_id와 같은 형식)를 만든다."""
    key = step.step_key
    return f'forklift:{key.run_id}/{key.task_id}/{key.command_id}'


def test_eight_storage_slots_and_ab_stations_are_wired() -> None:
    """
    여덟 저장 칸과 별도 작업장 A/B가 좌표 설정과 Mock 관측에 모두 있다.

    8기 확장 구현 전에는 strict xfail로 격리했고, 구현이 확인된 뒤 통과
    시험으로 바꿨다.
    """
    slots = load_facility_slots(CONFIG_DIR / FACILITY_SLOTS_FILE)
    assert set(IBC_IDS) <= set(slots)
    assert set(TANK_ORDER) == set(IBC_IDS)
    # A·B는 IBC 저장 칸과 별도의 작업장이다.
    assert set(STATIONS) == {'A', 'B'}
    assert set(STATIONS).isdisjoint(IBC_IDS)
    assert 'Filling' in slots['A'].usd_prim_path
    assert 'Filling' in slots['B'].usd_prim_path
    world = MockWorld()
    assert sorted(tank.tank_id for tank in world.tanks()) == sorted(IBC_IDS)
    assert [station.station_id for station in world.stations()] == ['A', 'B']


def test_overlap_record_is_n2_slot_approach_start_and_a_connect_start() -> None:
    """
    17.0s 병행 명령은 N_2 저장 칸 접근 시작과 A 배관 연결 시작이다.

    N_1 포크 인출 결과(16.5s) 뒤 두 명령이 같은 tick(17.0s)에 나가 17.0~18.0s
    구간이 겹친다. N_2의 B 이동은 그 뒤 단계다(기존 시험이 확인).
    """
    core, world = make_core()
    start(core, world)
    sent_times: list = []
    result_time: dict = {}

    def overlap_recorded() -> bool:
        connect = _facility_of([c for _, c in sent_times],
                               FacilityOp.CONNECT, 'N_1')
        n2_steps = _steps_of([c for _, c in sent_times], 'N_2')
        return (connect is not None and bool(n2_steps)
                and command_id(connect) in result_time
                and _step_identifier(n2_steps[0]) in result_time)

    _run_timed_until(core, world, sent_times, result_time, overlap_recorded)

    # N_1은 접근부터 포크 인출까지 8단계 순서 그대로다.
    n1_steps = _steps_of([c for _, c in sent_times], 'N_1')
    assert [step.action for step in n1_steps] == list(STEP_ACTIONS)
    lower_done, lower_ok = result_time[_step_identifier(
        next(step for step in n1_steps if step.action == 'lower'))]
    assert lower_ok
    withdraw_done, withdraw_ok = result_time[_step_identifier(
        next(step for step in n1_steps if step.action == 'withdraw_forks'))]
    assert withdraw_ok

    connect_command = _facility_of([c for _, c in sent_times],
                                   FacilityOp.CONNECT, 'N_1')
    connect_send = next(sent_sec for sent_sec, command in sent_times
                        if command is connect_command)
    connect_id = command_id(connect_command)
    connect_done, connect_ok = result_time[connect_id]
    assert connect_ok
    n2_approach = _steps_of([c for _, c in sent_times], 'N_2')[0]
    n2_send = next(sent_sec for sent_sec, command in sent_times
                   if isinstance(command, ForkliftCommand)
                   and command.step is n2_approach)
    n2_done, n2_ok = result_time[_step_identifier(n2_approach)]
    assert n2_ok

    # 기록의 정체: N_2 저장 칸 접근 시작 + A 배관 연결 시작.
    assert n2_approach.target == 'N_2'
    assert n2_approach.step_key.command_id.endswith('/s0-drive')
    assert connect_command.station_id == 'A'
    assert connect_command.key.command_id.endswith('/s0-connect')
    # 두 시작 모두 포크 인출 결과 뒤다(인출 결과 전엔 반입 예약이 남아 있다).
    assert connect_send >= lower_done
    assert connect_send >= withdraw_done
    assert n2_send >= withdraw_done
    # 실제 기록된 겹침: 같은 tick 시작(17.0s), 연결 종료 18.0s, 접근 종료 19.0s.
    assert connect_send == pytest.approx(17.0)
    assert n2_send == pytest.approx(17.0)
    assert withdraw_done == pytest.approx(16.5)
    assert lower_done == pytest.approx(14.5)
    assert connect_done == pytest.approx(18.0)
    assert n2_done == pytest.approx(19.0)
    assert connect_send < n2_done
    assert n2_send < connect_done
    print(f'[overlap 17.0s] N_2 저장 칸 접근 시작 id={_step_identifier(n2_approach)} '
          f'sent={n2_send:.1f}s done={n2_done:.1f}s | '
          f'A 배관 연결 시작 id={connect_id} sent={connect_send:.1f}s '
          f'done={connect_done:.1f}s | N_1 포크 인출 결과={withdraw_done:.1f}s')


def test_supply_valve_opens_only_during_fill_and_connect_claims_no_motion() -> None:
    """
    공급 밸브는 연결 뒤 주입 중에만 열리고, 연결만으로 움직이지 않는다.

    이 시험이 보는 밸브는 작업장 공급 밸브다. IBC 상부 입구 밸브 개방·폐쇄
    확인 신호는 Mock에 없어 검증하지 않으며, 통과로 판정하지 않는다.
    """
    core, world = make_core()
    start(core, world)
    sent_times: list = []
    result_time: dict = {}
    _run_timed_until(core, world, sent_times, result_time, lambda:
                     _facility_of([c for _, c in sent_times],
                                  FacilityOp.CONNECT, 'N_1') is not None)
    # 연결 전: 밸브 닫힘, 공급 없음, 양 없음.
    assert world.facility.query_station('A').valve_state == VALVE_CLOSED
    station = next(view for view in world.stations() if view.station_id == 'A')
    assert not station.supply_flowing and not station.pipe_connected
    assert station.volume_l is None
    assert world.facility.query_tank('N_1').volume_l == 0.0

    # 연결 결과만으로는 아무것도 움직이지 않는다. 주입 요청은 연결 결과를
    # 반영한 같은 주기의 tick에서 나가므로, 반영 직후·tick 전 경계를 본다.
    connect_id = command_id(_facility_of([c for _, c in sent_times],
                                         FacilityOp.CONNECT, 'N_1'))
    for _ in range(MAX_STEPS):
        if connect_id in result_time:
            break
        results = world.advance(STEP_SEC)
        for result in results:
            identifier = _result_identifier(result)
            if identifier:
                result_time.setdefault(identifier, (world.now, result.success))
        deliver(core, world, results)
        observe(core, world)
    else:
        raise AssertionError('연결 결과가 기록되지 않았습니다')
    connect_done, connect_ok = result_time[connect_id]
    assert connect_ok
    assert _facility_of([c for _, c in sent_times], FacilityOp.FILL, 'N_1') is None
    assert world.facility.query_station('A').valve_state == VALVE_CLOSED
    assert world.facility.query_station('A').volume_l == 0.0
    assert world.facility.query_tank('N_1').location_id == 'A'
    placed = next(tank for tank in world.tanks() if tank.tank_id == 'N_1')
    assert placed.phase == TankPhase.PLACED
    # 연결 이후 지게차가 N_1을 다시 움직이지 않았다(하차 8단계가 전부다).
    withdraw_done, _ = result_time[_step_identifier(next(
        step for step in _steps_of([c for _, c in sent_times], 'N_1')
        if step.action == 'withdraw_forks'))]
    assert len(_steps_of([c for _, c in sent_times], 'N_1')) == 8
    assert all(step_sent <= withdraw_done for step_sent, _ in
               [(sent_sec, step) for sent_sec, command in sent_times
                if isinstance(command, ForkliftCommand)
                and command.step.command.task_id == 'N_1'
                for step in [command.step]])

    # 이제 tick이 주입을 보낸다. 주입 요청은 연결 결과 반영 뒤에 나간다.
    timed_tick(core, world, sent_times, result_time)
    fill_send = next(sent_sec for sent_sec, command in sent_times
                     if isinstance(command, FacilityCommand)
                     and command.operation == FacilityOp.FILL
                     and command.tank_id == 'N_1')
    assert fill_send >= connect_done
    # 주입 중에만 공급 밸브가 열린다. 이때도 IBC는 A에 그대로 있다.
    _run_timed_until(core, world, sent_times, result_time, lambda:
                     world.facility.query_station('A').fill_state == FILL_ACTIVE)
    assert world.facility.query_station('A').valve_state == VALVE_OPEN
    assert next(view for view in world.stations()
                if view.station_id == 'A').supply_flowing
    assert world.facility.query_tank('N_1').location_id == 'A'
    # 900 L 도달 뒤 해제: 밸브 다시 닫힘, 양 900 L 유지.
    _run_timed_until(core, world, sent_times, result_time, lambda:
                     _facility_of([c for _, c in sent_times],
                                  FacilityOp.DISCONNECT, 'N_1') is not None)
    disconnect_id = command_id(_facility_of([c for _, c in sent_times],
                                            FacilityOp.DISCONNECT, 'N_1'))
    _run_timed_until(core, world, sent_times, result_time,
                     lambda: disconnect_id in result_time)
    assert world.facility.query_station('A').valve_state == VALVE_CLOSED
    assert world.facility.query_tank('N_1').volume_l == 900.0


def test_stale_observations_hold_the_run_and_resume_recovers() -> None:
    """진행 중 관측 단절은 정지로 이어지고, 신선한 관측 뒤 재개로 이어간다."""
    core, world = make_core()
    sent: list = []
    start(core, world)
    run_until(core, world, sent, lambda: bool(_steps_of(sent, 'N_1')))
    # 관측 전달을 끊고(센서 단절) 시간만 진행한다. 장치 결과는 계속 온다.
    for _ in range(20):
        if core.supervisor.mode == SafetyMode.HOLD:
            break
        deliver(core, world, world.advance(STEP_SEC))
        for command in core.tick(world.now):
            deliver(core, world, [world.apply(command)])
    else:
        raise AssertionError('관측 단절이 정지로 이어지지 않았습니다: '
                             + ' / '.join(core.events[-8:]))
    assert core.controller.state == RunState.RUNNING
    assert any('관측 단절' in event for event in core.events)
    # 정지 중에는 새 정상 작업 명령이 나가지 않는다(안전 정지 유지 명령은 제외).
    work_before = [c for c in sent
                   if isinstance(c, (ForkliftCommand, FacilityCommand))]
    deliver(core, world, world.advance(STEP_SEC))
    for command in core.tick(world.now):
        deliver(core, world, [world.apply(command)])
    work_after = [c for c in sent
                  if isinstance(c, (ForkliftCommand, FacilityCommand))]
    assert work_after == work_before
    # 진행 중이던 결과가 정리되면(기다리는 명령 없음) 운영자 재개로 이어간다.
    run_until(core, world, sent,
              lambda: all(not job.awaiting for job in core.jobs.values()))
    observe(core, world)
    ok, message = core.resume(world.now)
    assert ok, message
    assert core.supervisor.mode == SafetyMode.CLEAR
    run_until(core, world, sent,
              lambda: core.controller.state == RunState.COMPLETED)
    assert all(world.facility.query_tank(t).volume_l == 900.0 for t in IBC_IDS)


def _cycle_dropping(core, world, sent: list, dropped: str) -> None:
    """지정한 명령의 결과를 누락시킨 채 노드 주기를 돌린다(결과 누락 회귀용)."""
    results = [result for result in world.advance(STEP_SEC)
               if _result_identifier(result) != dropped]
    deliver(core, world, results)
    observe(core, world)
    for command in core.tick(world.now):
        sent.append(command)
        deliver(core, world, [world.apply(command)])


def test_missing_forklift_result_times_out_to_cancel_and_reset() -> None:
    """결과가 오지 않은 지게차 단계는 기한 초과 취소→정지→리셋으로 이어진다."""
    config = replace(load_task_config(CONFIG_DIR / TASK_CONFIG_FILE),
                     forklift_result_timeout_sec=0.2)
    # 기한이 실제 단계 시간보다 짧아야 하므로 이 시험에서만 단계를 빠르게 한다.
    core = TaskManagerCore('ibc8-missing', config,
                           load_facility_slots(CONFIG_DIR / FACILITY_SLOTS_FILE),
                           0.0)
    world = MockWorld(MockTiming(forklift_step_sec=0.4))
    sent: list = []
    start(core, world)
    run_until(core, world, sent, lambda: bool(_steps_of(sent, 'N_1')))
    dropped = _step_identifier(_steps_of(sent, 'N_1')[0])
    for _ in range(20):
        if any(isinstance(command, CancelCommand) for command in sent):
            break
        _cycle_dropping(core, world, sent, dropped)
    else:
        raise AssertionError('결과 누락이 취소로 이어지지 않았습니다: '
                             + ' / '.join(core.events[-8:]))
    cancelled = next(command for command in sent if isinstance(command, CancelCommand))
    assert '결과 기한 초과' in cancelled.reason
    assert any('결과 기한 초과' in event for event in core.events)
    assert core.supervisor.mode == SafetyMode.HOLD
    run_until(core, world, sent, lambda: core.controller.state == RunState.HOLD)
    # 정지 상태에서 재개는 막히고 리셋으로만 다시 시작한다.
    assert not core.resume(world.now)[0]
    previous_run = core.run_id
    run_until(core, world, sent, lambda: core.supervisor.safety_confirmed(world.now))
    assert core.reset(world.now)[0]
    run_until(core, world, sent, lambda: core.run_id != previous_run)
    start(core, world)
    run_until(core, world, sent,
              lambda: core.controller.state == RunState.COMPLETED)
    assert all(world.facility.query_tank(t).volume_l == 900.0 for t in IBC_IDS)
