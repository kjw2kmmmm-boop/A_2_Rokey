"""시설 모의 공급 차단과 중앙 안전 감독기의 관측 연계를 검증한다."""

from solvent.facility.mock_facility import MockFacility, VALVE_OPEN
from solvent.task_manager.safety_supervisor import (
    ActionKind,
    LeakCause,
    LeakPhase,
    RobotObservation,
    SafetySupervisor,
    StationObservation,
)


def test_both_cutoffs_require_observation_before_isolation() -> None:
    """B의 정지 관측 전에는 배정과 잠금·청소 진행을 막고 실제 모의량을 보존한다."""
    run_id = 'integration-run'
    stations = ('A', 'B')
    facility = MockFacility()
    supervisor = SafetySupervisor(
        run_id, stations, ('forklift',), 'forklift', 0.0,
        observation_max_age_sec=2.0, cutoff_timeout_sec=1.0,
        cutoff_max_attempts=2, step_timeout_sec=5.0,
    )
    for station in stations:
        assert facility.register_tank(station).success
        assert facility.move_tank(station, station).success
        assert facility.connect_pipe(station, station).success
        assert facility.begin_fill(station, station).success

    assert facility.advance(1.0).success
    actions = supervisor.detect_leak(1.0, 'leak-1', LeakCause.SUPPLY_LINE)
    cutoff_targets = {action.target for action in actions
                      if action.kind == ActionKind.CUTOFF_SUPPLY}
    assert cutoff_targets == set(stations)
    for station in stations:
        assert facility.request_stop(station, 'leak-1').success
    assert facility.observe_supply_stopped('A').success

    assert facility.advance(0.5).success
    for station in stations:
        snapshot = facility.query_station(station)
        assert supervisor.observe_station(run_id, snapshot.stamp_sec, StationObservation(
            station, snapshot.valve_state == VALVE_OPEN, True, snapshot.volume_l, None, None))
    assert supervisor.observe_robot(run_id, 1.5, RobotObservation('forklift', True, False))
    assert not supervisor.observe_station('old-run', 1.5, StationObservation(
        'B', False, True, 10.0, None, None))
    assert not supervisor.dispatch_allowed(1.5)
    assert not facility.disconnect_pipe('B').success
    assert supervisor.tick(1.5) == ()
    assert supervisor.leak_phase == LeakPhase.ISOLATING

    assert facility.observe_supply_stopped('B').success
    assert facility.advance(0.25).success
    snapshot = facility.query_station('B')
    assert supervisor.observe_station(run_id, snapshot.stamp_sec, StationObservation(
        'B', snapshot.valve_state == VALVE_OPEN, True, snapshot.volume_l, None, None))
    tick_actions = supervisor.tick(1.75)
    # 유출 대응의 자동 해체는 사라졌다: 롤백 요청 없이 연결이 유지된다.
    assert tick_actions == ()
    assert supervisor.leak_phase == LeakPhase.INSPECT_SOURCE
    assert facility.query_station('B').tank_id == 'B'
    assert facility.query_tank('A').volume_l == 10.0
    assert facility.query_tank('B').volume_l == 15.0
