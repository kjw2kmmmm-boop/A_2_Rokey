"""
Deterministic in-memory history adapter for PKG-07 (mock only).

This module checks the central history rules before the real DB/UI contract
is integrated (MODULE_INTERFACE_SPEC I08/I09): an event id is immutable, the
same event replayed with the same id is accepted as a duplicate, a different
event with an existing id is rejected as a conflict, late events are kept in
occurred-at order, and every failure is returned explicitly.

It is not a ROS node, does not write to any database, and does not define
the official event schema. Time is only taken from event.occurred_at.
"""
from dataclasses import dataclass
from datetime import datetime, timedelta
from typing import Dict, List, Optional, Tuple

CODE_RECORDED = 'RECORDED'
CODE_DUPLICATE = 'DUPLICATE'
CODE_LATE_ACCEPTED = 'LATE_ACCEPTED'
CODE_CONFLICT = 'EVENT_ID_CONFLICT'
CODE_INVALID_INPUT = 'INVALID_INPUT'
CODE_NOT_FOUND = 'NOT_FOUND'

_UTC_OFFSET = timedelta(0)


@dataclass(frozen=True)
class HistoryEvent:
    """
    One mock history event.

    The id is part of the frozen dataclass, so it cannot change after the
    event is created. payload is opaque mock text; it exists so that a
    conflict (same id, different content) can be detected without deciding
    the real DB columns.

    :param event_id: immutable non-empty event identifier.
    :param event_type: mock event label (the real labels are undecided).
    :param occurred_at: UTC ISO-8601 timestamp ending in ``Z``.
    :param payload: opaque mock content; defaults to an empty string.
    """

    event_id: str
    event_type: str
    occurred_at: str
    payload: str = ''

    def __post_init__(self) -> None:
        """Validate fields so invalid events cannot be constructed."""
        _validate_event(self)


@dataclass(frozen=True)
class HistoryResult:
    """Explicit outcome of a mock history request."""

    success: bool
    code: str
    message: str
    event: Optional[HistoryEvent] = None


def _fail(code: str, message: str) -> HistoryResult:
    """Build a failed result with an explicit code."""
    return HistoryResult(False, code, message)


def _ok(event: HistoryEvent, code: str, message: str) -> HistoryResult:
    """Build a successful result that carries the stored event."""
    return HistoryResult(True, code, message, event)


def _is_text(value: object) -> bool:
    """Return True for a non-empty string."""
    return isinstance(value, str) and value.strip() != ''


def _parse_utc(value: object) -> datetime:
    """
    Parse a UTC ISO-8601 string ending in ``Z``.

    :raises ValueError: when the value is not a UTC ISO-8601 timestamp.
    """
    if not isinstance(value, str) or not value.endswith('Z'):
        raise ValueError(
            f'occurred_at must be UTC ISO-8601 ending in Z: {value!r}')
    try:
        parsed = datetime.fromisoformat(value[:-1] + '+00:00')
    except ValueError as error:
        raise ValueError(
            f'occurred_at is not ISO-8601: {value!r}') from error
    if parsed.utcoffset() != _UTC_OFFSET:
        raise ValueError(f'occurred_at must be UTC: {value!r}')
    return parsed


def _validate_event(event: HistoryEvent) -> None:
    """
    Validate an event's fields.

    :raises ValueError: when the id/type/payload is invalid or the timestamp
        is not UTC ISO-8601.
    """
    if not _is_text(event.event_id):
        raise ValueError(f'event_id must be a non-empty string: '
                         f'{event.event_id!r}')
    if not _is_text(event.event_type):
        raise ValueError(f'event_type must be a non-empty string: '
                         f'{event.event_type!r}')
    if not isinstance(event.payload, str):
        raise ValueError(f'payload must be a string: {event.payload!r}')
    _parse_utc(event.occurred_at)


class MockHistory:
    """
    In-memory history store with idempotent ids and occurred-at ordering.

    Events are stored once per event id. Appending an equal event again is
    reported as a duplicate, not as a second record. Appending a different
    event with an existing id is rejected and the stored event is kept.
    Reading the history returns a new tuple sorted by (occurred_at, arrival).
    """

    def __init__(self) -> None:
        """Create an empty history."""
        self._events: Dict[str, HistoryEvent] = {}
        self._occurred: Dict[str, datetime] = {}
        self._arrival: Dict[str, int] = {}
        self._next_arrival = 0
        self._latest_occurred: Optional[datetime] = None

    def __len__(self) -> int:
        """Return the number of stored events (duplicates excluded)."""
        return len(self._events)

    def append(self, event: HistoryEvent) -> HistoryResult:
        """
        Store one mock event and report the outcome explicitly.

        The same event (same id and same content) may be appended more than
        once; it is stored once and answered with CODE_DUPLICATE. The same id
        with different content is rejected with CODE_CONFLICT. An event older
        than the latest accepted event is stored and answered with
        CODE_LATE_ACCEPTED.

        :param event: event to store.
        :return: explicit success/failure result.
        """
        if not isinstance(event, HistoryEvent):
            return _fail(CODE_INVALID_INPUT,
                         f'event must be a HistoryEvent: {event!r}')
        try:
            occurred = _parse_utc(event.occurred_at)
        except ValueError as error:
            return _fail(CODE_INVALID_INPUT, str(error))

        existing = self._events.get(event.event_id)
        if existing is not None:
            if existing == event:
                return _ok(existing, CODE_DUPLICATE,
                           f'[event={event.event_id}] duplicate ignored')
            return _fail(CODE_CONFLICT,
                         f'[event={event.event_id}] id already used by a '
                         f'different event')

        late = (self._latest_occurred is not None
                and occurred < self._latest_occurred)
        self._events[event.event_id] = event
        self._occurred[event.event_id] = occurred
        self._arrival[event.event_id] = self._next_arrival
        self._next_arrival += 1
        if self._latest_occurred is None or occurred > self._latest_occurred:
            self._latest_occurred = occurred

        if late:
            return _ok(event, CODE_LATE_ACCEPTED,
                       f'[event={event.event_id}] late event stored in '
                       f'occurred-at order')
        return _ok(event, CODE_RECORDED,
                   f'[event={event.event_id}] stored')

    def get_event(self, event_id: str) -> HistoryResult:
        """
        Look up one stored event.

        :param event_id: event id to look up.
        :return: the event, or an explicit NOT_FOUND/INVALID_INPUT failure.
        """
        if not _is_text(event_id):
            return _fail(CODE_INVALID_INPUT,
                         f'event_id must be a non-empty string: '
                         f'{event_id!r}')
        event = self._events.get(event_id)
        if event is None:
            return _fail(CODE_NOT_FOUND,
                         f'[event={event_id}] not found')
        return _ok(event, 'OK', f'[event={event_id}] found')

    def events(self) -> Tuple[HistoryEvent, ...]:
        """
        Return stored events sorted by occurred_at, then arrival order.

        :return: an immutable snapshot; mutating it cannot change the store.
        """
        ordered: List[HistoryEvent] = sorted(
            self._events.values(),
            key=lambda item: (self._occurred[item.event_id],
                              self._arrival[item.event_id]))
        return tuple(ordered)
