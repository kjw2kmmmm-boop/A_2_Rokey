"""SQLite tests for the reused-schema history store (PKG-07, no ROS)."""
from pathlib import Path
import sqlite3

import pytest
from solvent.history.history_store import (
    build_history_response,
    CODE_CONFLICT,
    CODE_DUPLICATE,
    CODE_NOT_FOUND,
    CODE_RECORDED,
    default_schema_path,
    handle_history_request,
    history_query_from_ui_request,
    HistoryQuery,
    HistoryStore,
)

T0 = '2026-12-12T00:00:00Z'
T1 = '2026-12-12T00:00:10Z'
T2 = '2026-12-12T00:00:20Z'
T3 = '2026-12-12T00:00:30Z'
NEXT_DAY = '2026-12-13T00:00:00Z'


@pytest.fixture
def db_path(tmp_path: Path) -> Path:
    """Return a temporary SQLite file path."""
    return tmp_path / 'history.sqlite'


@pytest.fixture
def store(db_path: Path):
    """Yield a store with the reused schema applied to a temporary file."""
    connection = sqlite3.connect(db_path)
    history = HistoryStore(connection)
    history.apply_schema()
    yield history
    connection.close()


def test_reused_schema_file_is_found() -> None:
    assert default_schema_path().is_file()
    assert default_schema_path().parent.name == 'db'


def test_apply_schema_is_idempotent(store: HistoryStore) -> None:
    store.apply_schema()


def test_leak_event_record_duplicate_conflict(store: HistoryStore) -> None:
    first = store.record_leak_event('L1', 'N1', T0, T1, 'success')
    assert (first.success, first.code) == (True, CODE_RECORDED)
    again = store.record_leak_event('L1', 'N1', T0, T1, 'success')
    assert (again.success, again.code) == (True, CODE_DUPLICATE)
    other = store.record_leak_event('L1', 'N2', T0, T1, 'success')
    assert (other.success, other.code) == (False, CODE_CONFLICT)


def test_failure_code_rule(store: HistoryStore) -> None:
    with pytest.raises(ValueError):
        store.record_task('T1', 'patrol', T0, T1, 'failed')
    with pytest.raises(ValueError):
        store.record_task('T1', 'patrol', T0, T1, 'success', 'X')
    with pytest.raises(ValueError):
        store.record_task('T1', 'patrol', T0, T1, 'canceled', 'CANCELED')
    result = store.record_task('T1', 'patrol', T0, T1, 'failed', 'CANCELED')
    assert result.success


def test_rejects_non_utc_and_reversed_time(store: HistoryStore) -> None:
    with pytest.raises(ValueError):
        store.record_leak_event('L1', 'N1', '2026-12-12T09:00:00+09:00',
                                T1, 'success')
    with pytest.raises(ValueError):
        store.record_leak_event('L1', 'N1', T1, T0, 'success')


def test_valve_enum_and_replay(store: HistoryStore) -> None:
    with pytest.raises(ValueError):
        store.record_valve_operation('T1', 'North_01', 'ball', 'open',
                                     'success', T0, T1)
    first = store.record_valve_operation('T1', 'North_01', 'lever', 'close',
                                         'failed', T0, T1, 'TIMEOUT', 'stuck')
    again = store.record_valve_operation('T1', 'North_01', 'lever', 'close',
                                         'failed', T0, T1, 'TIMEOUT', 'stuck')
    assert first.code == CODE_RECORDED
    assert again.code == CODE_DUPLICATE


def test_interruption_resume(store: HistoryStore) -> None:
    store.record_task_interruption('T1', 'L1')
    resumed = store.record_task_resume('T1', 'L1', T2)
    assert resumed.success
    missing = store.record_task_resume('T1', 'L1', T3)
    assert (missing.success, missing.code) == (False, CODE_NOT_FOUND)


def test_records_persist_after_reconnect(db_path: Path) -> None:
    connection = sqlite3.connect(db_path)
    HistoryStore(connection).apply_schema()
    HistoryStore(connection).record_leak_event('L1', 'S5', T0, T1, 'success')
    connection.close()

    reopened = sqlite3.connect(db_path)
    rows = HistoryStore(reopened).query_history(HistoryQuery())
    reopened.close()
    assert [(row.category, row.zone) for row in rows] == [('leak', 'S5')]


def _seed(store: HistoryStore) -> None:
    store.record_leak_event('L1', 'N1', T0, T1, 'success')
    store.record_task('T1', 'leak_response', T0, T2, 'failed', 'ESTOP')
    store.record_valve_operation('T1', 'North_01', 'lever', 'close',
                                 'success', T1, T2)
    store.record_robot_fault('forklift', 'estop', T3, 'T1')
    store.record_leak_event('L2', 'S1', NEXT_DAY, NEXT_DAY, 'success')


def test_query_filters(store: HistoryStore) -> None:
    _seed(store)
    all_rows = store.query_history(HistoryQuery())
    assert [row.category for row in all_rows] == [
        'leak', 'fault', 'task', 'valve', 'leak']
    day = store.query_history(HistoryQuery('2026-12-12', '2026-12-12'))
    assert len(day) == 4
    zone = store.query_history(HistoryQuery(zone='N1'))
    assert [(row.category, row.zone) for row in zone] == [('leak', 'N1')]
    valve = store.query_history(HistoryQuery(category='valve'))
    assert [row.result for row in valve] == ['success']
    with pytest.raises(ValueError):
        HistoryQuery('2026-12-13', '2026-12-12')
    with pytest.raises(ValueError):
        HistoryQuery(category='cleaning')


def test_history_limit_applies_after_filtering_and_sorting(store: HistoryStore) -> None:
    """필터에 맞는 기록 중 최신 100건을 반환한다."""
    for index in range(101):
        stamp = f'2026-12-12T00:{index // 60:02d}:{index % 60:02d}Z'
        assert store.record_leak_event(f'L{index}', 'N1', T0, stamp, 'success').success
    assert store.record_leak_event('newest', 'S1', NEXT_DAY, NEXT_DAY, 'success').success

    assert len(store.query_history(HistoryQuery())) == 100
    rows = store.query_history(HistoryQuery(zone='N1'))
    assert len(rows) == 100
    assert rows[0].time == '2026-12-12T00:01:40.000000Z'
    assert rows[-1].time == '2026-12-12T00:00:01.000000Z'


def test_statistics(store: HistoryStore) -> None:
    _seed(store)
    leak = {row['zone']: row for row in store.average_leak_response()}
    assert leak['N1']['count'] == 1
    assert leak['N1']['average_seconds'] == pytest.approx(10.0, abs=1e-3)
    valve = store.valve_statistics()
    assert valve[0]['attempts'] == 1 and valve[0]['successes'] == 1


def test_response_shape_for_frontend(store: HistoryStore) -> None:
    _seed(store)
    response = build_history_response(
        store.query_history(HistoryQuery(category='task')))
    assert response == {'records': [{
        'time': '2026-12-12T00:00:20.000000Z', 'zone': '-',
        'category': 'task', 'result': 'failed'}]}


def test_ui_request_mapping() -> None:
    empty = history_query_from_ui_request(
        {'from': '', 'to': '', 'zone': '', 'type': ''})
    assert empty == HistoryQuery()
    leak = history_query_from_ui_request(
        {'from': '2026-12-12', 'to': '2026-12-12', 'zone': 'N3',
         'type': '누출'})
    assert leak.category == 'leak' and leak.zone == 'N3'
    assert leak.to_time == '2026-12-12T23:59:59.999999Z'
    for unmapped in ('주입', '청소', '적재'):
        with pytest.raises(ValueError):
            history_query_from_ui_request({'type': unmapped})
    with pytest.raises(ValueError):
        history_query_from_ui_request(None)


def test_history_handler_distinguishes_empty_results_and_failed_queries(
    store: HistoryStore,
) -> None:
    """빈 결과, 지원 전 필터, 정상 조회를 각각 표현한다."""
    assert handle_history_request(store, {}) == {
        'success': True, 'message': '', 'records': [],
    }
    invalid = handle_history_request(store, {'type': '주입'})
    assert invalid['success'] is False and invalid['message']
    assert invalid['records'] == []

    _seed(store)
    result = handle_history_request(store, {})
    assert result['success'] is True
    assert [row['type'] for row in result['records']] == [
        '누출', '에러', '작업', '밸브', '누출',
    ]
    leak = handle_history_request(store, {'type': '누출', 'zone': 'N1'})
    assert leak['records'] == [{
        'time': '2026-12-12T00:00:10.000000Z', 'zone': 'N1',
        'type': '누출', 'result': 'success',
    }]
