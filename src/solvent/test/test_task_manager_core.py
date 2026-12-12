"""중앙 명령 계약과 정상 작업 배정의 모의 단위 시험."""

from dataclasses import replace

from solvent.task_manager.command_contract import CommandKey, CommandPhase, CommandTracker
from solvent.task_manager.normal_scheduler import (
    finish_slot_available,
    propose_work,
    TANK_ORDER,
    TankObservation,
    TankPhase,
    WorkKind,
    WorkProposal,
)
from solvent.task_manager.reservations import ReservationBook, Resource, ResourceKind
from solvent.task_manager.world_state import WorldState


def test_fill_finish_gap_rejects_conflicting_or_unknown_times() -> None:
    """외부에서 정한 종료 간격과 관측 불가 시각을 검증한다."""
    assert not finish_slot_available(100, (90,), 15)
    assert finish_slot_available(105, (90,), 15)
    assert not finish_slot_available(100, (float('nan'),), 15)


def test_late_result_requires_observed_stop() -> None:
    """마감 시각에 도착한 성공과 다른 실행의 정지 이벤트를 거부한다."""
    key = CommandKey('run', 'task', 'command')
    tracker = CommandTracker(key, deadline_sec=10, stop_timeout_sec=3)
    assert tracker.receive(key, CommandPhase.ACCEPTED, 1)
    assert not tracker.receive(key, CommandPhase.SUCCEEDED, 10)
    assert tracker.phase == CommandPhase.STOP_REQUIRED
    assert not tracker.receive(replace(key, run_id='previous'), CommandPhase.STOPPED, 11)
    assert tracker.receive(key, CommandPhase.STOPPED, 11)
    assert not tracker.receive(key, CommandPhase.STOPPED, 12)


def test_accepted_failure_starts_a_bounded_stop_wait() -> None:
    """수락 후 실패를 즉시 반영하고 정지 확인 기한을 적용한다."""
    key = CommandKey('run', 'task', 'command')
    tracker = CommandTracker(key, deadline_sec=10, stop_timeout_sec=3)
    assert tracker.receive(key, CommandPhase.ACCEPTED, 1)
    assert tracker.receive(key, CommandPhase.FAILED, 2)
    assert tracker.phase == CommandPhase.STOP_REQUIRED
    assert tracker.expire(5)
    assert tracker.phase == CommandPhase.STOP_UNCONFIRMED
    assert tracker.receive(key, CommandPhase.STOPPED, 6)


def test_fill_candidate_survives_an_unrelated_tank_in_transit() -> None:
    """운반 중인 IBC가 다른 작업장의 주입 후보를 지우지 않는다."""
    tanks = tuple(TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER)
    tanks = (
        replace(tanks[0], location='A', phase=TankPhase.PLACED),
        replace(tanks[1], location='lift', phase=TankPhase.IN_TRANSIT),
        *tanks[2:],
    )
    assert propose_work(
        tanks, frozenset({'B'}), frozenset({'A'}), frozenset(), frozenset(), 'B',
    ) == (WorkProposal(WorkKind.FILL, 'N_1', 'A'),)


def test_parallel_proposals_use_different_stations() -> None:
    """한 작업장에 주입을 시작하는 동안 다른 작업장으로 빈 IBC를 배정한다."""
    tanks = tuple(TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER)
    tanks = (replace(tanks[0], location='A', phase=TankPhase.PLACED), *tanks[1:])
    assert propose_work(
        tanks, frozenset({'B'}), frozenset({'A'}), frozenset(), frozenset(), 'B',
    ) == (
        WorkProposal(WorkKind.DELIVER, 'N_2', 'B'),
        WorkProposal(WorkKind.FILL, 'N_1', 'A'),
    )


def test_full_connected_tank_is_not_returned() -> None:
    """목표량 도달만으로 회수 후보를 만들지 않는다."""
    tanks = tuple(TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER)
    tanks = (replace(tanks[0], location='A', phase=TankPhase.FULL), *tanks[1:])
    assert propose_work(
        tanks, frozenset(), frozenset(), frozenset({'A'}), frozenset(), 'A',
    ) == ()


def test_returns_disconnected_tank_when_stations_are_occupied() -> None:
    """빈 IBC가 남아 있어도 작업장 둘이 점유되면 회수로 자리를 확보한다."""
    tanks = tuple(TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER)
    tanks = (
        replace(tanks[0], location='A', phase=TankPhase.DISCONNECTED),
        replace(tanks[1], location='B', phase=TankPhase.FULL),
        *tanks[2:],
    )
    assert propose_work(
        tanks, frozenset(), frozenset(), frozenset({'A'}), frozenset(), 'B',
    ) == (WorkProposal(WorkKind.RETURN, 'N_1', 'A'),)


def test_incomplete_observation_and_existing_reservations_block_dispatch() -> None:
    """확인되지 않은 IBC 또는 이미 예약된 로봇을 배정에 사용하지 않는다."""
    tanks = tuple(TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER)
    assert propose_work(
        tanks[:-1], frozenset({'A'}), frozenset(), frozenset(), frozenset(), 'A',
    ) == ()
    book = ReservationBook()
    book.claim('active-task', (Resource(ResourceKind.ROBOT, 'lift'),))
    assert propose_work(
        tanks, frozenset({'A'}), frozenset(), frozenset(), frozenset(book.snapshot()), 'A',
    ) == ()


def test_six_tanks_return_home_in_mock() -> None:
    """모의 완료 관측만으로 6기 주입 및 원위치 경로를 검증한다."""
    tanks = {tank: TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER}
    world = WorldState('mock')
    reservations = ReservationBook()
    deliveries = []
    preferred = 'A'
    for tick in range(3 * len(TANK_ORDER)):
        for tank in tanks.values():
            assert world.observe_tank('mock', tick, tank)
        snapshot = world.snapshot(tick, 1)
        assert snapshot is not None
        proposals = propose_work(
            snapshot, frozenset({'A', 'B'}), frozenset({'A', 'B'}),
            frozenset({'A', 'B'}), frozenset(reservations.snapshot()), preferred,
        )
        assert proposals
        for work in proposals:
            assert reservations.claim(work.tank_id, work.resources()) == work.resources()
        for work in proposals:
            tank = tanks[work.tank_id]
            if work.kind == WorkKind.DELIVER:
                deliveries.append(work.tank_id)
                tanks[work.tank_id] = replace(
                    tank, phase=TankPhase.PLACED, location=work.station,
                )
                preferred = 'B' if work.station == 'A' else 'A'
            elif work.kind == WorkKind.FILL:
                tanks[work.tank_id] = replace(tank, phase=TankPhase.DISCONNECTED)
            else:
                tanks[work.tank_id] = replace(
                    tank, phase=TankPhase.RETURNED, location=work.tank_id,
                )
            assert reservations.release(work.tank_id, work.resources()) == work.resources()
        if all(tank.phase == TankPhase.RETURNED for tank in tanks.values()):
            break
    assert deliveries == list(TANK_ORDER)
    assert all(
        tank.phase == TankPhase.RETURNED and tank.location == tank.tank_id
        for tank in tanks.values()
    )
    assert propose_work(
        tuple(tanks.values()), frozenset({'A', 'B'}), frozenset({'A', 'B'}),
        frozenset({'A', 'B'}), frozenset(), preferred,
    ) == ()


def test_world_state_requires_complete_current_run_observations() -> None:
    """다른 실행, 순서가 뒤바뀐 관측과 오래되거나 미래인 스냅샷을 거부한다."""
    world = WorldState('current')
    tanks = tuple(TankObservation(tank, tank, TankPhase.EMPTY) for tank in TANK_ORDER)
    for tank in tanks[:-1]:
        assert world.observe_tank('current', 5, tank)
    assert not world.observe_tank('previous', 5, tanks[-1])
    assert world.snapshot(5, 1) is None
    assert world.observe_tank('current', 6, tanks[-1])
    assert not world.observe_tank('current', 5, tanks[-1])
    assert world.snapshot(5, 1) is None
    assert world.snapshot(6, 1) == tanks
    assert world.snapshot(7, 1) is None
