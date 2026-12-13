"""
Independent A/B mock facility for PKG-04 (I06 logical requests only).

This is a deterministic, virtual-time mock used for testing. It is not a
ROS node, does not command any real valve or pipe, and does not implement
any safety policy. ROS types/names and the real facility contract are not
decided yet (MODULE_INTERFACE_SPEC I06/I09), so results use plain Python
dataclasses.

Covered requests: connect_pipe, disconnect_pipe, begin_fill, stop_fill,
resume_fill, query_station, query_tank, can_move_tank, advance (virtual
time). Not covered: rollback_pipe, emergency_cutoff, real valve feedback.
"""
from dataclasses import dataclass
from typing import Dict, Iterable, Optional

from solvent.facility.fill_model import (
    advance_volume_l,
    DEFAULT_FILL_RATE_LPS,
    DEFAULT_TARGET_VOLUME_L,
    is_finite_number,
    mass_from_volume_kg,
    validate_volume_l,
)

DEFAULT_STATION_IDS = ('A', 'B')

PIPE_DISCONNECTED = 'DISCONNECTED'
PIPE_CONNECTED = 'CONNECTED'

VALVE_CLOSED = 'CLOSED'
VALVE_OPEN = 'OPEN'

FILL_IDLE = 'IDLE'
FILL_ACTIVE = 'FILLING'
FILL_STOPPING = 'STOPPING'
FILL_STOPPED = 'STOPPED'
FILL_COMPLETE = 'COMPLETE'
FLOWING_STATES = (FILL_ACTIVE, FILL_STOPPING)

CODE_OK = 'OK'
CODE_ALREADY_STOPPED = 'ALREADY_STOPPED'
CODE_STOP_REQUESTED = 'STOP_REQUESTED'
CODE_INVALID_INPUT = 'INVALID_INPUT'
CODE_UNKNOWN_STATION = 'UNKNOWN_STATION'
CODE_UNKNOWN_TANK = 'UNKNOWN_TANK'
CODE_STATION_BUSY = 'STATION_BUSY'
CODE_TANK_CONNECTED = 'TANK_CONNECTED'
CODE_TANK_NOT_AT_STATION = 'TANK_NOT_AT_STATION'
CODE_LOCATION_OCCUPIED = 'LOCATION_OCCUPIED'
CODE_NOT_CONNECTED = 'NOT_CONNECTED'
CODE_TANK_MISMATCH = 'TANK_MISMATCH'
CODE_FILL_ACTIVE = 'FILL_ACTIVE'
CODE_NOT_STOPPED = 'NOT_STOPPED'
CODE_TARGET_REACHED = 'TARGET_REACHED'


@dataclass(frozen=True)
class FacilityResult:
    """Outcome of a mock request (success flag, code, human message)."""

    success: bool
    code: str
    message: str


@dataclass(frozen=True)
class StationStatus:
    """
    Snapshot of one station at virtual time stamp_sec.

    volume_l / mass_kg describe the connected tank (None if none).
    """

    station_id: str
    pipe_state: str
    valve_state: str
    fill_state: str
    tank_id: Optional[str]
    volume_l: Optional[float]
    mass_kg: Optional[float]
    target_l: Optional[float]
    stop_reason: Optional[str]
    stamp_sec: float


@dataclass(frozen=True)
class TankStatus:
    """Snapshot of one tank at virtual time stamp_sec."""

    tank_id: str
    volume_l: float
    mass_kg: float
    connected_station_id: Optional[str]
    stamp_sec: float
    location_id: Optional[str] = None


class _Station:
    """Mutable per-station state; stations never share state."""

    def __init__(self, station_id: str) -> None:
        self.station_id = station_id
        self.tank_id: Optional[str] = None
        self.fill_state = FILL_IDLE
        self.target_l: Optional[float] = None
        self.stop_reason: Optional[str] = None

    @property
    def valve_state(self) -> str:
        # The mock valve is open only while actively filling.
        return VALVE_OPEN if self.fill_state in FLOWING_STATES else VALVE_CLOSED

    @property
    def pipe_state(self) -> str:
        return PIPE_CONNECTED if self.tank_id is not None else PIPE_DISCONNECTED


def _is_valid_id(value: object) -> bool:
    return isinstance(value, str) and value.strip() != ''


def _ok(message: str, code: str = CODE_OK) -> FacilityResult:
    return FacilityResult(True, code, message)


def _fail(code: str, message: str) -> FacilityResult:
    return FacilityResult(False, code, message)


class MockFacility:
    """
    Deterministic mock of independent fill stations (default A and B).

    Time only moves through advance(dt_sec); there is no wall clock.
    """

    def __init__(self, station_ids: Iterable[str] = DEFAULT_STATION_IDS,
                 fill_rate_lps: float = DEFAULT_FILL_RATE_LPS) -> None:
        """
        Create the mock.

        :param station_ids: unique non-empty station ids.
        :param fill_rate_lps: fill rate in L/s (default 900 L / 90 s).
        :raises ValueError: on invalid ids or rate.
        """
        ids = list(station_ids)
        if not ids or not all(_is_valid_id(i) for i in ids):
            raise ValueError(f'station_ids must be non-empty strings: {ids!r}')
        if len(set(ids)) != len(ids):
            raise ValueError(f'station_ids must be unique: {ids!r}')
        if not is_finite_number(fill_rate_lps) or fill_rate_lps <= 0.0:
            raise ValueError(
                f'fill_rate_lps must be finite and > 0: {fill_rate_lps!r}')
        self._stations: Dict[str, _Station] = {i: _Station(i) for i in ids}
        self._tank_volumes_l: Dict[str, float] = {}
        self._tank_locations: Dict[str, str] = {}
        self._fill_rate_lps = float(fill_rate_lps)
        self._now_sec = 0.0

    @property
    def now_sec(self) -> float:
        """Return the current virtual time in seconds."""
        return self._now_sec

    # ---- tanks -----------------------------------------------------------

    def register_tank(self, tank_id: str,
                      initial_volume_l: float = 0.0) -> FacilityResult:
        """Add a tank to the mock with an initial volume in liters."""
        if not _is_valid_id(tank_id):
            return _fail(CODE_INVALID_INPUT, f'invalid tank_id: {tank_id!r}')
        if tank_id in self._tank_volumes_l:
            return _fail(CODE_INVALID_INPUT,
                         f'[tank={tank_id}] already registered')
        try:
            volume_l = validate_volume_l(initial_volume_l)
        except ValueError as error:
            return _fail(CODE_INVALID_INPUT, f'[tank={tank_id}] {error}')
        self._tank_volumes_l[tank_id] = volume_l
        return _ok(f'[tank={tank_id}] registered at {volume_l} L')

    def move_tank(self, tank_id: str, location_id: str) -> FacilityResult:
        """Set a mock tank location after checking pipe and occupancy state."""
        if not _is_valid_id(location_id):
            return _fail(CODE_INVALID_INPUT, 'location_id must be non-empty')
        result = self.can_move_tank(tank_id)
        if not result.success:
            return result
        if any(other != tank_id and location == location_id
               for other, location in self._tank_locations.items()):
            return _fail(CODE_LOCATION_OCCUPIED, f'[location={location_id}] occupied')
        self._tank_locations[tank_id] = location_id
        return _ok(f'[tank={tank_id}][location={location_id}] moved')

    def _station_of_tank(self, tank_id: str) -> Optional[str]:
        for station in self._stations.values():
            if station.tank_id == tank_id:
                return station.station_id
        return None

    # ---- pipe ------------------------------------------------------------

    def _lookup(self, station_id: object,
                tank_id: object = None, need_tank: bool = False
                ) -> tuple[Optional[_Station], Optional[FacilityResult]]:
        """Return (station, error_result) after validating ids."""
        if not _is_valid_id(station_id):
            return None, _fail(CODE_INVALID_INPUT,
                               f'invalid station_id: {station_id!r}')
        station = self._stations.get(station_id)
        if station is None:
            return None, _fail(CODE_UNKNOWN_STATION,
                               f'[station={station_id}] unknown')
        if need_tank:
            if not _is_valid_id(tank_id):
                return None, _fail(CODE_INVALID_INPUT,
                                   f'invalid tank_id: {tank_id!r}')
            if tank_id not in self._tank_volumes_l:
                return None, _fail(CODE_UNKNOWN_TANK,
                                   f'[tank={tank_id}] unknown')
        return station, None

    def connect_pipe(self, station_id: str, tank_id: str) -> FacilityResult:
        """Mock-connect a station pipe to a tank (valve stays closed)."""
        station, error = self._lookup(station_id, tank_id, need_tank=True)
        if error:
            return error
        if station.tank_id is not None:
            return _fail(CODE_STATION_BUSY,
                         f'[station={station_id}] already connected to '
                         f'tank {station.tank_id}')
        other = self._station_of_tank(tank_id)
        if other is not None:
            return _fail(CODE_TANK_CONNECTED,
                         f'[tank={tank_id}] already connected at '
                         f'station {other}')
        if self._tank_locations.get(tank_id) != station_id:
            return _fail(CODE_TANK_NOT_AT_STATION,
                         f'[tank={tank_id}] not at station {station_id}')
        station.tank_id = tank_id
        station.fill_state = FILL_IDLE
        station.target_l = None
        station.stop_reason = None
        return _ok(f'[station={station_id}][tank={tank_id}] connected')

    def disconnect_pipe(self, station_id: str) -> FacilityResult:
        """Mock-disconnect; rejected while filling (stop_fill first)."""
        station, error = self._lookup(station_id)
        if error:
            return error
        if station.tank_id is None:
            return _fail(CODE_NOT_CONNECTED,
                         f'[station={station_id}] not connected')
        if station.fill_state in FLOWING_STATES:
            return _fail(CODE_FILL_ACTIVE,
                         f'[station={station_id}] filling, stop first')
        tank_id = station.tank_id
        station.tank_id = None
        station.fill_state = FILL_IDLE
        station.target_l = None
        station.stop_reason = None
        return _ok(f'[station={station_id}][tank={tank_id}] disconnected')

    def can_move_tank(self, tank_id: str) -> FacilityResult:
        """Report whether the mock allows moving a tank (not connected)."""
        if not _is_valid_id(tank_id):
            return _fail(CODE_INVALID_INPUT, f'invalid tank_id: {tank_id!r}')
        if tank_id not in self._tank_volumes_l:
            return _fail(CODE_UNKNOWN_TANK, f'[tank={tank_id}] unknown')
        station_id = self._station_of_tank(tank_id)
        if station_id is not None:
            return _fail(CODE_TANK_CONNECTED,
                         f'[tank={tank_id}] connected at station '
                         f'{station_id}, move not allowed')
        return _ok(f'[tank={tank_id}] not connected')

    # ---- fill ------------------------------------------------------------

    def _check_fill_start(self, station: _Station,
                          tank_id: str) -> Optional[FacilityResult]:
        if station.tank_id is None:
            return _fail(CODE_NOT_CONNECTED,
                         f'[station={station.station_id}] not connected')
        if station.tank_id != tank_id:
            return _fail(CODE_TANK_MISMATCH,
                         f'[station={station.station_id}] connected to '
                         f'{station.tank_id}, not {tank_id}')
        if station.fill_state in FLOWING_STATES:
            return _fail(CODE_FILL_ACTIVE,
                         f'[station={station.station_id}] already filling')
        return None

    def begin_fill(self, station_id: str, tank_id: str,
                   target_l: float = DEFAULT_TARGET_VOLUME_L
                   ) -> FacilityResult:
        """Start a mock fill from the tank's current volume to target_l."""
        station, error = self._lookup(station_id, tank_id, need_tank=True)
        if error:
            return error
        try:
            target_l = validate_volume_l(target_l)
        except ValueError as exc:
            return _fail(CODE_INVALID_INPUT, f'[station={station_id}] {exc}')
        error = self._check_fill_start(station, tank_id)
        if error:
            return error
        volume_l = self._tank_volumes_l[tank_id]
        if volume_l >= target_l:
            return _fail(CODE_TARGET_REACHED,
                         f'[tank={tank_id}] volume {volume_l} L >= '
                         f'target {target_l} L')
        station.target_l = target_l
        station.fill_state = FILL_ACTIVE
        station.stop_reason = None
        return _ok(f'[station={station_id}][tank={tank_id}] fill started '
                   f'{volume_l} -> {target_l} L')

    def resume_fill(self, station_id: str, tank_id: str) -> FacilityResult:
        """Resume a stopped fill toward its previous target (remaining)."""
        station, error = self._lookup(station_id, tank_id, need_tank=True)
        if error:
            return error
        error = self._check_fill_start(station, tank_id)
        if error:
            return error
        if station.fill_state != FILL_STOPPED or station.target_l is None:
            return _fail(CODE_NOT_STOPPED,
                         f'[station={station_id}] no stopped fill to resume')
        volume_l = self._tank_volumes_l[tank_id]
        if volume_l >= station.target_l:
            return _fail(CODE_TARGET_REACHED,
                         f'[tank={tank_id}] nothing remaining')
        station.fill_state = FILL_ACTIVE
        station.stop_reason = None
        return _ok(f'[station={station_id}][tank={tank_id}] fill resumed, '
                   f'{station.target_l - volume_l} L remaining')

    def stop_fill(self, station_id: str, reason: str) -> FacilityResult:
        """Simulate an immediate stop with confirmed feedback."""
        result = self.request_stop(station_id, reason)
        if result.code != CODE_STOP_REQUESTED:
            return result
        return self.observe_supply_stopped(station_id)

    def request_stop(self, station_id: str, reason: str) -> FacilityResult:
        """
        Accept a mock cutoff request without confirming that supply stopped.

        Repeated requests retain the first stop reason while awaiting feedback.
        """
        station, error = self._lookup(station_id)
        if error:
            return error
        if not _is_valid_id(reason):
            return _fail(CODE_INVALID_INPUT, f'invalid reason: {reason!r}')
        if station.fill_state == FILL_STOPPING:
            return _ok(f'[station={station_id}] stop pending', CODE_STOP_REQUESTED)
        if station.fill_state != FILL_ACTIVE:
            return _ok(f'[station={station_id}] not filling, valve closed',
                       CODE_ALREADY_STOPPED)
        station.fill_state = FILL_STOPPING
        station.stop_reason = reason
        return _ok(f'[station={station_id}] stop requested', CODE_STOP_REQUESTED)

    def observe_supply_stopped(self, station_id: str) -> FacilityResult:
        """Apply simulated supply-stop feedback and report the final volume."""
        station, error = self._lookup(station_id)
        if error:
            return error
        if station.fill_state == FILL_ACTIVE:
            return _fail(CODE_FILL_ACTIVE, f'[station={station_id}] no stop pending')
        if station.fill_state != FILL_STOPPING:
            return _ok(f'[station={station_id}] already stopped', CODE_ALREADY_STOPPED)
        volume_l = self._tank_volumes_l[station.tank_id]
        station.fill_state = (
            FILL_COMPLETE if volume_l >= station.target_l else FILL_STOPPED)
        return _ok(f'[station={station_id}][tank={station.tank_id}] stopped '
                   f'at {volume_l} L ({station.stop_reason})')

    # ---- time ------------------------------------------------------------

    def advance(self, dt_sec: float) -> FacilityResult:
        """Advance virtual time and every active fill by dt_sec seconds."""
        if not is_finite_number(dt_sec) or dt_sec < 0.0:
            return _fail(CODE_INVALID_INPUT,
                         f'dt_sec must be finite and >= 0: {dt_sec!r}')
        next_stamp_sec = self._now_sec + float(dt_sec)
        if not is_finite_number(next_stamp_sec):
            return _fail(CODE_INVALID_INPUT, 'virtual time exceeds float range')
        for station in self._stations.values():
            if station.fill_state not in FLOWING_STATES:
                continue
            volume_l = advance_volume_l(
                self._tank_volumes_l[station.tank_id], station.target_l,
                self._fill_rate_lps, dt_sec)
            self._tank_volumes_l[station.tank_id] = volume_l
            if station.fill_state == FILL_ACTIVE and volume_l >= station.target_l:
                station.fill_state = FILL_COMPLETE
        self._now_sec = next_stamp_sec
        return _ok(f'advanced to {self._now_sec} s')

    # ---- queries ---------------------------------------------------------

    def query_station(self, station_id: str) -> StationStatus:
        """Return a station snapshot; raises ValueError for bad ids."""
        station, error = self._lookup(station_id)
        if error:
            raise ValueError(error.message)
        volume_l = mass_kg = None
        if station.tank_id is not None:
            volume_l = self._tank_volumes_l[station.tank_id]
            mass_kg = mass_from_volume_kg(volume_l)
        return StationStatus(
            station_id=station.station_id,
            pipe_state=station.pipe_state,
            valve_state=station.valve_state,
            fill_state=station.fill_state,
            tank_id=station.tank_id,
            volume_l=volume_l,
            mass_kg=mass_kg,
            target_l=station.target_l,
            stop_reason=station.stop_reason,
            stamp_sec=self._now_sec,
        )

    def query_tank(self, tank_id: str) -> TankStatus:
        """Return a tank snapshot; raises ValueError for bad ids."""
        if not _is_valid_id(tank_id) or tank_id not in self._tank_volumes_l:
            raise ValueError(f'unknown tank_id: {tank_id!r}')
        volume_l = self._tank_volumes_l[tank_id]
        return TankStatus(
            tank_id=tank_id,
            volume_l=volume_l,
            mass_kg=mass_from_volume_kg(volume_l),
            connected_station_id=self._station_of_tank(tank_id),
            stamp_sec=self._now_sec,
            location_id=self._tank_locations.get(tank_id),
        )
