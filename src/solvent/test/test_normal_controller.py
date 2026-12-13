"""모의 관측을 사용한 중앙 제어 정상 흐름과 실패 회귀 시험."""

from dataclasses import replace

from solvent.task_manager.command_contract import CommandPhase
from solvent.task_manager.normal_controller import NormalController, RunState
from solvent.task_manager.normal_scheduler import STATIONS, TANK_ORDER, TankObservation, TankPhase
from solvent.task_manager.world_state import WorldState

STATION_SET = frozenset(STATIONS)


def initial_tanks() -> dict[str, TankObservation]:
    """6기의 초기 상태를 생성한다."""
    return {tank: TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER}


def test_normal_run_reaches_completed() -> None:
    """명시적 Start 후 실제 관측에 해당하는 모의 결과로 6기를 원위치시킨다."""
    world = WorldState('normal')
    controller = NormalController(world, 20, 10, 3)
    assert not controller.prepare(0, True)
    assert controller.dispatch(0, STATION_SET, STATION_SET, STATION_SET) == ()
    tanks = initial_tanks()
    for tank in tanks.values():
        assert world.observe_tank(world.run_id, 0, tank)
    assert controller.prepare(0, True)
    assert not controller.start(0, False)
    assert controller.start(0, True)

    for tick in range(1, 20):
        for tank in tanks.values():
            assert world.observe_tank(world.run_id, tick, tank)
        assignments = controller.dispatch(tick, STATION_SET, STATION_SET, STATION_SET)
        if controller.state == RunState.COMPLETED:
            break
        assert assignments
        for assignment in assignments:
            work = assignment.work
            key = assignment.key
            assert controller.receive(key, CommandPhase.ACCEPTED, tick)
            assert not controller.receive(key, CommandPhase.SUCCEEDED, tick)
            phase, location = {
                'DELIVER': (TankPhase.PLACED, work.station),
                'FILL': (TankPhase.DISCONNECTED, work.station),
                'RETURN': (TankPhase.RETURNED, work.tank_id),
            }[work.kind.name]
            tanks[work.tank_id] = replace(tanks[work.tank_id], phase=phase, location=location)
            assert world.observe_tank(world.run_id, tick + 0.5, tanks[work.tank_id])
            assert controller.receive(key, CommandPhase.SUCCEEDED, tick + 0.5)
            assert not controller.receive(key, CommandPhase.SUCCEEDED, tick + 0.5)
    assert controller.state == RunState.COMPLETED


def test_timeout_blocks_new_dispatch_even_after_stop_confirmed() -> None:
    """마감 뒤 늦은 성공을 버리고 정지 후에도 자동으로 작업을 재개하지 않는다."""
    world = WorldState('timeout')
    for tank in initial_tanks().values():
        assert world.observe_tank(world.run_id, 0, tank)
    controller = NormalController(world, 20, 2, 1)
    assert controller.prepare(0, True)
    assert controller.start(0, True)
    assignment, = controller.dispatch(0, STATION_SET, STATION_SET, STATION_SET)
    assert controller.receive(assignment.key, CommandPhase.ACCEPTED, 1)
    assert controller.expire(2) == (assignment.key,)
    assert controller.state == RunState.HOLD
    assert not controller.receive(assignment.key, CommandPhase.SUCCEEDED, 3)
    assert controller.receive(assignment.key, CommandPhase.STOPPED, 4)
    assert controller.expire(4) == ()
    assert not controller.start(4, True)
    assert controller.dispatch(4, STATION_SET, STATION_SET, STATION_SET) == ()
