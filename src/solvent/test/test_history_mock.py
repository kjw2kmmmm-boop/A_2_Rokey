"""Test the PKG-07 in-memory history adapter without ROS or a DB."""
from dataclasses import FrozenInstanceError

import pytest
from solvent.history import mock_history as mh
from solvent.history.mock_history import HistoryEvent, MockHistory


def make_event(event_id: str = 'e1', event_type: str = 'LEAK_DETECTED',
               occurred_at: str = '2026-12-12T00:00:00Z',
               payload: str = 'zone=A') -> HistoryEvent:
    """Build a valid mock event."""
    return HistoryEvent(event_id, event_type, occurred_at, payload)


# ---- event immutability ----------------------------------------------------

def test_event_id_is_immutable() -> None:
    """An existing event id cannot be reassigned."""
    event = make_event()
    with pytest.raises(FrozenInstanceError):
        event.event_id = 'other'


@pytest.mark.parametrize('kwargs', [{'event_id': ''},
                                    {'event_id': '  '},
                                    {'event_id': None},
                                    {'event_type': ''},
                                    {'payload': None},
                                    {'occurred_at': ''},
                                    {'occurred_at': '2026-12-12T00:00:00'},
                                    {'occurred_at': '2026-12-12T00:00:00+09:00'},
                                    {'occurred_at': 'not-a-timeZ'}])
def test_event_rejects_invalid_fields(kwargs: dict) -> None:
    """Reject bad ids, payloads and non-UTC timestamps at construction."""
    values = {'event_id': 'e1', 'event_type': 'LEAK_DETECTED',
              'occurred_at': '2026-12-12T00:00:00Z',
              'payload': 'zone=A'}
    values.update(kwargs)
    with pytest.raises(ValueError):
        HistoryEvent(**values)


# ---- duplicate and conflict handling --------------------------------------

def test_same_event_twice_is_duplicate() -> None:
    """The same event replayed is stored once and reported as duplicate."""
    history = MockHistory()
    first = history.append(make_event())
    second = history.append(make_event())

    assert first.success
    assert first.code == mh.CODE_RECORDED
    assert second.success
    assert second.code == mh.CODE_DUPLICATE
    assert second.event == first.event
    assert len(history) == 1


def test_same_id_different_event_is_conflict() -> None:
    """A different event with an existing id is rejected, first kept."""
    history = MockHistory()
    original = make_event()
    assert history.append(original).code == mh.CODE_RECORDED

    conflict = history.append(
        make_event(occurred_at='2026-12-12T00:00:05Z', payload='zone=B'))
    assert not conflict.success
    assert conflict.code == mh.CODE_CONFLICT
    assert conflict.event is None
    assert len(history) == 1
    assert history.get_event('e1').event == original


def test_distinct_ids_same_content_are_stored() -> None:
    """Only the id decides identity, not the other fields."""
    history = MockHistory()
    assert history.append(make_event('e1')).success
    assert history.append(make_event('e2')).success
    assert len(history) == 2


# ---- late event ordering ---------------------------------------------------

def test_late_event_is_sorted_by_occurred_at() -> None:
    """A late event is accepted and placed before later events."""
    history = MockHistory()
    later = make_event('late', occurred_at='2026-12-12T00:00:00.500Z')
    earlier = make_event('early', occurred_at='2026-12-12T00:00:00Z')

    assert history.append(later).code == mh.CODE_RECORDED
    result = history.append(earlier)

    assert result.success
    assert result.code == mh.CODE_LATE_ACCEPTED
    assert [event.event_id for event in history.events()] == ['early', 'late']


def test_equal_timestamps_keep_arrival_order() -> None:
    """Events with the same timestamp keep the order they arrived in."""
    history = MockHistory()
    stamp = '2026-12-12T00:00:00Z'
    assert history.append(make_event('second', occurred_at=stamp)).success
    assert history.append(make_event('first', occurred_at=stamp)).success

    assert [event.event_id for event in history.events()] == \
        ['second', 'first']


def test_duplicate_does_not_change_order() -> None:
    """Replaying an old event does not move it to the end."""
    history = MockHistory()
    first = make_event('first', occurred_at='2026-12-12T00:00:00Z')
    second = make_event('second', occurred_at='2026-12-12T00:00:01Z')
    history.append(first)
    history.append(second)

    assert history.append(first).code == mh.CODE_DUPLICATE
    assert [event.event_id for event in history.events()] == \
        ['first', 'second']


# ---- explicit failure results ---------------------------------------------

def test_append_rejects_non_event() -> None:
    """A non-event object is rejected without raising."""
    history = MockHistory()
    result = history.append({'event_id': 'e1'})  # type: ignore[arg-type]

    assert not result.success
    assert result.code == mh.CODE_INVALID_INPUT
    assert len(history) == 0


def test_append_rejects_event_bypassing_validation() -> None:
    """The adapter rechecks an event whose timestamp was forced invalid."""
    history = MockHistory()
    event = make_event()
    object.__setattr__(event, 'occurred_at', 'not-a-time')

    result = history.append(event)

    assert not result.success
    assert result.code == mh.CODE_INVALID_INPUT
    assert len(history) == 0


def test_get_event_missing_and_invalid() -> None:
    """Lookups return explicit failures instead of raising."""
    history = MockHistory()
    history.append(make_event())

    missing = history.get_event('unknown')
    assert not missing.success
    assert missing.code == mh.CODE_NOT_FOUND
    assert missing.event is None

    invalid = history.get_event('')
    assert not invalid.success
    assert invalid.code == mh.CODE_INVALID_INPUT


def test_get_event_returns_stored_event() -> None:
    """A known id returns the stored event."""
    history = MockHistory()
    event = make_event()
    history.append(event)

    result = history.get_event(event.event_id)

    assert result.success
    assert result.code == 'OK'
    assert result.event == event


def test_events_snapshot_is_immutable() -> None:
    """The returned history cannot be assigned into."""
    history = MockHistory()
    history.append(make_event())

    snapshot = history.events()

    assert isinstance(snapshot, tuple)
    with pytest.raises(TypeError):
        snapshot[0] = make_event('other')  # type: ignore[index]
    assert list(history.events()) == list(snapshot)
