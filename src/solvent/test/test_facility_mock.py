"""Test the PKG-04 mock facility and fill math without ROS or Isaac."""
import pytest
from solvent.facility import fill_model
from solvent.facility import mock_facility as mf
from solvent.facility.fill_model import (
    advance_volume_l,
    DEFAULT_FILL_RATE_LPS,
    mass_from_volume_kg,
)
from solvent.facility.mock_facility import MockFacility


def make_facility() -> MockFacility:
    """Build A/B mock with two empty tanks."""
    facility = MockFacility()
    assert facility.register_tank('T1').success
    assert facility.register_tank('T2').success
    assert facility.move_tank('T1', 'A').success
    assert facility.move_tank('T2', 'B').success
    return facility


# ---- fill math -------------------------------------------------------------

def test_mass_endpoints() -> None:
    """0 L is 60 kg and 900 L is 1032 kg."""
    assert mass_from_volume_kg(0.0) == pytest.approx(60.0)
    assert mass_from_volume_kg(900.0) == pytest.approx(1032.0)
    assert mass_from_volume_kg(450.0) == pytest.approx(546.0)


def test_default_rate_is_900l_per_90s() -> None:
    """Default rate is 10 L/s."""
    assert DEFAULT_FILL_RATE_LPS == pytest.approx(10.0)


@pytest.mark.parametrize('volume', [-0.1, 900.1, float('nan'),
                                    float('inf'), True, '10', None])
def test_mass_rejects_invalid_volume(volume: object) -> None:
    """Reject non-finite, out-of-range and non-numeric volumes."""
    with pytest.raises(ValueError):
        mass_from_volume_kg(volume)


def test_advance_volume_clamps_to_target() -> None:
    """Never pass the target, even with a large step."""
    assert advance_volume_l(0.0, 900.0, 10.0, 1000.0) == 900.0
    assert advance_volume_l(895.0, 900.0, 10.0, 0.25) == pytest.approx(897.5)
    assert advance_volume_l(900.0, 900.0, 10.0, 5.0) == 900.0


@pytest.mark.parametrize('args', [(0, 900, 0, 1), (0, 900, -1, 1),
                                  (0, 900, 10, -1),
                                  (0, 900, 10, float('nan')),
                                  (0, 901, 10, 1)])
def test_advance_volume_rejects_invalid(args: tuple) -> None:
    """Reject bad rate, dt or target."""
    with pytest.raises(ValueError):
        advance_volume_l(*args)


# ---- construction / validation --------------------------------------------

@pytest.mark.parametrize('kwargs', [{'station_ids': []},
                                    {'station_ids': ['A', 'A']},
                                    {'station_ids': ['A', '']},
                                    {'fill_rate_lps': 0.0},
                                    {'fill_rate_lps': float('nan')}])
def test_constructor_rejects_invalid(kwargs: dict) -> None:
    """Reject bad station ids or rate."""
    with pytest.raises(ValueError):
        MockFacility(**kwargs)


def test_register_tank_validation() -> None:
    """Reject duplicate ids and invalid volumes."""
    facility = make_facility()
    assert facility.register_tank('T1').code == mf.CODE_INVALID_INPUT
    assert facility.register_tank('').code == mf.CODE_INVALID_INPUT
    assert facility.register_tank('T3', 901.0).code == mf.CODE_INVALID_INPUT
    assert facility.register_tank('T4', float('nan')).success is False
    assert facility.register_tank('T5', 300.0).success


def test_unknown_ids() -> None:
    """Unknown station/tank ids are rejected with explicit codes."""
    facility = make_facility()
    assert facility.connect_pipe('C', 'T1').code == mf.CODE_UNKNOWN_STATION
    assert facility.connect_pipe('A', 'TX').code == mf.CODE_UNKNOWN_TANK
    assert facility.connect_pipe(None, 'T1').code == mf.CODE_INVALID_INPUT
    assert facility.stop_fill('C', 'x').code == mf.CODE_UNKNOWN_STATION
    assert facility.can_move_tank('TX').code == mf.CODE_UNKNOWN_TANK
    with pytest.raises(ValueError):
        facility.query_station('C')
    with pytest.raises(ValueError):
        facility.query_tank('TX')


# ---- connect / disconnect / move guard ------------------------------------

def test_connect_and_disconnect() -> None:
    """Connect leaves the valve closed; disconnect frees the tank."""
    facility = make_facility()
    assert facility.can_move_tank('T1').success
    result = facility.connect_pipe('A', 'T1')
    assert result.success and result.code == mf.CODE_OK
    status = facility.query_station('A')
    assert status.pipe_state == mf.PIPE_CONNECTED
    assert status.valve_state == mf.VALVE_CLOSED
    assert status.fill_state == mf.FILL_IDLE
    assert status.tank_id == 'T1'
    assert status.mass_kg == pytest.approx(60.0)
    assert facility.can_move_tank('T1').code == mf.CODE_TANK_CONNECTED
    assert facility.query_tank('T1').connected_station_id == 'A'

    assert facility.disconnect_pipe('A').success
    status = facility.query_station('A')
    assert status.pipe_state == mf.PIPE_DISCONNECTED
    assert status.tank_id is None and status.volume_l is None
    assert facility.can_move_tank('T1').success
    assert facility.disconnect_pipe('A').code == mf.CODE_NOT_CONNECTED


def test_duplicate_tank_connection_rejected() -> None:
    """One tank cannot be connected to both A and B."""
    facility = make_facility()
    assert facility.connect_pipe('A', 'T1').success
    result = facility.connect_pipe('B', 'T1')
    assert not result.success and result.code == mf.CODE_TANK_CONNECTED
    assert facility.query_station('B').pipe_state == mf.PIPE_DISCONNECTED


def test_connect_requires_delivery_and_connected_tank_cannot_move() -> None:
    """Require the tank at the station and prevent moving it while connected."""
    facility = MockFacility()
    assert facility.register_tank('N_1').success
    assert facility.move_tank('N_1', 'N_1').success
    assert facility.connect_pipe('A', 'N_1').code == mf.CODE_TANK_NOT_AT_STATION
    assert facility.move_tank('N_1', 'A').success
    assert facility.connect_pipe('A', 'N_1').success
    assert facility.move_tank('N_1', 'N_1').code == mf.CODE_TANK_CONNECTED
    assert facility.query_tank('N_1').location_id == 'A'
    assert facility.disconnect_pipe('A').success
    assert facility.move_tank('N_1', 'N_1').success


def test_delivery_to_occupied_station_keeps_original_location() -> None:
    """Reject a second tank at a station even with its pipe disconnected."""
    facility = make_facility()
    assert facility.move_tank('T2', 'A').code == mf.CODE_LOCATION_OCCUPIED
    assert facility.query_tank('T2').location_id == 'B'


def test_busy_station_rejected() -> None:
    """A connected station cannot take a second tank."""
    facility = make_facility()
    assert facility.connect_pipe('A', 'T1').success
    assert facility.connect_pipe('A', 'T2').code == mf.CODE_STATION_BUSY
    assert facility.query_station('A').tank_id == 'T1'


def test_disconnect_rejected_while_filling() -> None:
    """Disconnect requires the fill to be stopped first."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    assert facility.disconnect_pipe('A').code == mf.CODE_FILL_ACTIVE
    assert facility.query_station('A').valve_state == mf.VALVE_OPEN
    assert facility.stop_fill('A', 'test').success
    assert facility.disconnect_pipe('A').success


# ---- fill --------------------------------------------------------------------

def test_full_fill_900l_in_90s() -> None:
    """Reach 900 L / 1032 kg at exactly 90 s and close the valve."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    assert facility.begin_fill('A', 'T1').success
    for _ in range(179):
        facility.advance(0.5)
    status = facility.query_station('A')
    assert status.fill_state == mf.FILL_ACTIVE
    assert status.volume_l == pytest.approx(895.0)
    facility.advance(0.5)
    status = facility.query_station('A')
    assert status.fill_state == mf.FILL_COMPLETE
    assert status.valve_state == mf.VALVE_CLOSED
    assert status.volume_l == 900.0
    assert status.mass_kg == pytest.approx(1032.0)
    assert status.stamp_sec == pytest.approx(90.0)
    facility.advance(10.0)
    assert facility.query_tank('T1').volume_l == 900.0


def test_small_steps_never_overfill() -> None:
    """0.1 s steps stay within [0, 900] and finish near 90 s."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    steps = 0
    while facility.query_station('A').fill_state == mf.FILL_ACTIVE:
        facility.advance(0.1)
        steps += 1
        assert 0.0 <= facility.query_tank('T1').volume_l <= 900.0
        assert steps < 2000
    assert steps in (900, 901)
    assert facility.query_tank('T1').volume_l == 900.0


def test_stop_keeps_volume_and_resume_remaining() -> None:
    """Stop keeps actual volume; resume fills only the remainder."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    facility.advance(30.0)
    result = facility.stop_fill('A', 'operator')
    assert result.success and result.code == mf.CODE_OK
    status = facility.query_station('A')
    assert status.fill_state == mf.FILL_STOPPED
    assert status.valve_state == mf.VALVE_CLOSED
    assert status.stop_reason == 'operator'
    assert status.volume_l == pytest.approx(300.0)

    facility.advance(100.0)
    assert facility.query_tank('T1').volume_l == pytest.approx(300.0)

    assert facility.resume_fill('A', 'T1').success
    facility.advance(59.5)
    assert facility.query_station('A').fill_state == mf.FILL_ACTIVE
    facility.advance(0.5)
    status = facility.query_station('A')
    assert status.fill_state == mf.FILL_COMPLETE
    assert status.volume_l == 900.0


def test_cutoff_response_does_not_confirm_supply_stop() -> None:
    """Keep flow and prohibit release until stop feedback arrives."""
    facility = make_facility()
    assert facility.connect_pipe('A', 'T1').success
    assert facility.begin_fill('A', 'T1').success
    assert facility.request_stop('A', 'cutoff').code == mf.CODE_STOP_REQUESTED
    assert facility.query_station('A').valve_state == mf.VALVE_OPEN
    assert facility.disconnect_pipe('A').code == mf.CODE_FILL_ACTIVE
    assert facility.resume_fill('A', 'T1').code == mf.CODE_FILL_ACTIVE
    assert facility.advance(2.0).success
    assert facility.observe_supply_stopped('A').success
    assert facility.advance(3.0).success
    status = facility.query_station('A')
    assert status.valve_state == mf.VALVE_CLOSED
    assert status.fill_state == mf.FILL_STOPPED
    assert status.volume_l == 20.0
    assert facility.disconnect_pipe('A').success


def test_cutoff_stays_unconfirmed_when_mock_target_is_reached() -> None:
    """The simulated volume limit does not stand in for stop feedback."""
    facility = make_facility()
    assert facility.connect_pipe('A', 'T1').success
    assert facility.begin_fill('A', 'T1', 10.0).success
    assert facility.request_stop('A', 'cutoff').success
    assert facility.advance(5.0).success
    assert facility.query_station('A').volume_l == 10.0
    assert facility.query_station('A').fill_state == mf.FILL_STOPPING
    assert facility.disconnect_pipe('A').code == mf.CODE_FILL_ACTIVE
    assert facility.observe_supply_stopped('A').success
    assert facility.query_station('A').fill_state == mf.FILL_COMPLETE


def test_stop_is_idempotent() -> None:
    """Stopping a non-filling station succeeds with ALREADY_STOPPED."""
    facility = make_facility()
    assert facility.stop_fill('A', 'x').code == mf.CODE_ALREADY_STOPPED
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    facility.stop_fill('A', 'first')
    result = facility.stop_fill('A', 'second')
    assert result.success and result.code == mf.CODE_ALREADY_STOPPED
    assert facility.query_station('A').stop_reason == 'first'
    assert facility.stop_fill('A', '').code == mf.CODE_INVALID_INPUT


def test_fill_guards() -> None:
    """Fill requires connection, matching tank, valid target, not active."""
    facility = make_facility()
    assert facility.begin_fill('A', 'T1').code == mf.CODE_NOT_CONNECTED
    facility.connect_pipe('A', 'T1')
    assert facility.begin_fill('A', 'T2').code == mf.CODE_TANK_MISMATCH
    for target in (901.0, -1.0, float('nan'), 'x'):
        assert facility.begin_fill('A', 'T1', target).code == \
            mf.CODE_INVALID_INPUT
    assert facility.begin_fill('A', 'T1', 0.0).code == mf.CODE_TARGET_REACHED
    assert facility.resume_fill('A', 'T1').code == mf.CODE_NOT_STOPPED
    assert facility.begin_fill('A', 'T1').success
    assert facility.begin_fill('A', 'T1').code == mf.CODE_FILL_ACTIVE
    assert facility.resume_fill('A', 'T1').code == mf.CODE_FILL_ACTIVE


def test_partial_target_and_full_tank() -> None:
    """Custom target stops there; a full tank cannot start filling."""
    facility = MockFacility()
    facility.register_tank('T1', 100.0)
    facility.register_tank('FULL', 900.0)
    assert facility.move_tank('T1', 'A').success
    assert facility.move_tank('FULL', 'B').success
    facility.connect_pipe('A', 'T1')
    assert facility.begin_fill('A', 'T1', 400.0).success
    facility.advance(1000.0)
    status = facility.query_station('A')
    assert status.volume_l == 400.0
    assert status.fill_state == mf.FILL_COMPLETE
    assert status.target_l == 400.0
    facility.connect_pipe('B', 'FULL')
    assert facility.begin_fill('B', 'FULL').code == mf.CODE_TARGET_REACHED
    assert facility.resume_fill('A', 'T1').code == mf.CODE_NOT_STOPPED


def test_a_and_b_independent() -> None:
    """Stopping A does not affect B; both progress deterministically."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.connect_pipe('B', 'T2')
    facility.begin_fill('A', 'T1')
    facility.advance(10.0)
    facility.begin_fill('B', 'T2')
    facility.advance(10.0)
    facility.stop_fill('A', 'test')
    facility.advance(20.0)
    a_status = facility.query_station('A')
    b_status = facility.query_station('B')
    assert a_status.volume_l == pytest.approx(200.0)
    assert a_status.valve_state == mf.VALVE_CLOSED
    assert b_status.volume_l == pytest.approx(300.0)
    assert b_status.valve_state == mf.VALVE_OPEN
    assert b_status.fill_state == mf.FILL_ACTIVE


def test_volume_follows_tank_across_stations() -> None:
    """Volume belongs to the tank and persists after reconnection."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    facility.advance(15.0)
    facility.stop_fill('A', 'move')
    facility.disconnect_pipe('A')
    assert facility.move_tank('T2', 'S_2').success
    assert facility.move_tank('T1', 'B').success
    facility.connect_pipe('B', 'T1')
    status = facility.query_station('B')
    assert status.volume_l == pytest.approx(150.0)
    assert status.fill_state == mf.FILL_IDLE
    assert facility.resume_fill('B', 'T1').code == mf.CODE_NOT_STOPPED
    assert facility.begin_fill('B', 'T1').success
    facility.advance(75.0)
    assert facility.query_tank('T1').volume_l == 900.0


def test_deterministic_replay() -> None:
    """Same command sequence yields identical snapshots."""
    def run() -> tuple:
        facility = make_facility()
        facility.connect_pipe('A', 'T1')
        facility.connect_pipe('B', 'T2')
        facility.begin_fill('A', 'T1')
        facility.begin_fill('B', 'T2', 450.0)
        for _ in range(37):
            facility.advance(0.7)
        facility.stop_fill('A', 'x')
        facility.advance(3.3)
        return (facility.query_station('A'), facility.query_station('B'),
                facility.query_tank('T1'), facility.query_tank('T2'))

    assert run() == run()


@pytest.mark.parametrize('dt', [-1.0, float('nan'), float('inf'), None, True,
                                10**400])
def test_advance_rejects_invalid_dt(dt: object) -> None:
    """Invalid dt changes neither time nor volume."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    facility.advance(1.0)
    result = facility.advance(dt)
    assert result.code == mf.CODE_INVALID_INPUT
    assert facility.now_sec == pytest.approx(1.0)
    assert facility.query_tank('T1').volume_l == pytest.approx(10.0)


def test_advance_rejects_timestamp_overflow_before_changing_volume() -> None:
    """Overflow in elapsed time leaves active station state intact."""
    facility = make_facility()
    assert facility.advance(1e308).success
    assert facility.connect_pipe('A', 'T1').success
    assert facility.begin_fill('A', 'T1').success
    assert facility.advance(1e308).code == mf.CODE_INVALID_INPUT
    assert facility.now_sec == 1e308
    assert facility.query_tank('T1').volume_l == 0.0


def test_advance_zero_is_noop() -> None:
    """dt=0 is accepted and changes nothing."""
    facility = make_facility()
    facility.connect_pipe('A', 'T1')
    facility.begin_fill('A', 'T1')
    assert facility.advance(0.0).success
    assert facility.query_tank('T1').volume_l == 0.0


def test_module_constants() -> None:
    """Mock constants match T04 values."""
    assert fill_model.MAX_TANK_VOLUME_L == 900.0
    assert fill_model.EMPTY_TANK_MASS_KG == 60.0
    assert fill_model.FULL_TANK_MASS_KG == 1032.0
