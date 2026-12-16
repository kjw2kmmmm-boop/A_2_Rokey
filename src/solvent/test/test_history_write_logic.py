"""5-3 DB 쓰기 경로 시험: TM 기록 이벤트 → 기존 스키마 기록 → 재조회 (ROS 비의존).

합의 계약(/task_manager/history_event JSON: task_started·task_finished·
leak_detected·leak_stage·leak_finished)을 history_recorder(→ 쓰기 명령)와
history_apply(적용)로 임시 SQLite 위의 기존 HistoryStore에 연결해 검증한다.
운영 DB는 쓰지 않고 임시 파일만 쓴다.
"""

from contextlib import closing
from pathlib import Path
import json
import sqlite3

from solvent.history.history_apply import apply_command
from solvent.history.history_recorder import HistoryRecorder, WriteQueue
from solvent.history.history_store import (
    CODE_DUPLICATE,
    HistoryQuery,
    HistoryStore,
    handle_history_request,
)


def _event(kind, run_id='run-1', **fields):
    return {'kind': kind, 'run_id': run_id, 'event_utc': fields.pop(
        'event_utc', None), **fields}


def _take(recorder):
    return recorder.queue.take()


def _apply_all(store, recorder):
    applied = []
    for name, values in recorder.queue.take():
        ok, message = apply_command(store, name, values)
        assert ok, message
        applied.append((name, values))
    return applied


def test_task_start_and_finish_write_one_row(tmp_path: Path) -> None:
    """시작/종료 쌍은 tasks 한 행이고, 반복 종료는 명령도 저장도 없다."""
    recorder = HistoryRecorder()
    recorder.on_event(_event('task_started', task_id='run-1/N_1/1',
                             task_type='tank_transport', event_utc=T1), T1)
    assert _take(recorder) == []
    recorder.on_event(_event('task_finished', task_id='run-1/N_1/1',
                             task_type='tank_transport', result='success',
                             event_utc=T2), T2)
    commands = _take(recorder)
    assert [name for name, _ in commands] == ['task']
    values = commands[0][1]
    # DB 기본키는 다른 실행의 같은 번호와 충돌하지 않게 복합 문자열이다.
    assert values['task_id'] == 'run-1/run-1/N_1/1'
    assert values['started_at'] == T1 and values['ended_at'] == T2
    assert values['result'] == 'success' and 'failure_code' not in values
    # 같은 식별자의 반복 종료는 레코더에서 걸러진다(중복 방지).
    recorder.on_event(_event('task_finished', task_id='run-1/N_1/1',
                             result='success', event_utc=T3), T3)
    assert _take(recorder) == []


def test_failed_task_carries_failure_code() -> None:
    """실패 종료는 failure_code를 tasks 행에 넣는다."""
    recorder = HistoryRecorder()
    recorder.on_event(_event('task_started', task_id='run-1/N_1/1',
                             event_utc=T1), T1)
    recorder.on_event(_event('task_finished', task_id='run-1/N_1/1',
                             result='failed', failure_code='HOLD',
                             event_utc=T2), T2)
    values = _take(recorder)[0][1]
    assert values['result'] == 'failed' and values['failure_code'] == 'HOLD'


def test_leak_stages_buffer_until_finish_then_save_in_order(tmp_path: Path) -> None:
    """단계 기록은 FK 때문에 leak_finished까지 버퍼되고, 종료와 함께 나온다."""
    recorder = HistoryRecorder()
    recorder.on_event(_event('leak_detected', incident_id='run-1-spill-1',
                             zone='N_1', event_utc=T1), T1)
    recorder.on_event(_event('leak_stage', incident_id='run-1-spill-1',
                             stage='ISOLATING', event_utc=T1), T2)
    # 종료 전까지는 leak 행도 단계 행도 나오지 않는다(FK).
    assert _take(recorder) == []
    recorder.on_event(_event('leak_stage', incident_id='run-1-spill-1',
                             stage='CLEANING', event_utc=T3), T3)
    recorder.on_event(_event('recovery_approved',
                             incident_id='run-1-spill-1', event_utc=T3), T3)
    recorder.on_event(_event('leak_finished', incident_id='run-1-spill-1',
                             result='success', event_utc=T4), T4)
    commands = _take(recorder)
    # leak 행 + 감지·ISOLATING·CLEANING 단계 + 명시 복구 승인 단계.
    assert [name for name, _ in commands] == ['leak', 'stage', 'stage', 'stage',
                                              'stage']
    assert commands[0][1]['zone'] == 'N_1'
    assert commands[0][1]['detected_at'] == T1
    assert commands[1][1]['stage'] == '유출 감지'
    assert commands[2][1]['stage'] == 'ISOLATING'
    assert commands[3][1]['stage'] == 'CLEANING'
    assert commands[4][1]['stage'] == '복구 승인'
    # 종료 뒤의 늦은 단계는 버려진다(사건이 이미 담혔다).
    recorder.on_event(_event('leak_stage', incident_id='run-1-spill-1',
                             stage='CLEANING', event_utc=T5), T5)
    assert _take(recorder) == []


def test_failed_leak_keeps_failure_code_and_zone() -> None:
    """실패 종료는 failure_code를 넣고, 사건 ID만 있어도 zone 대체값으로 저장한다."""
    recorder = HistoryRecorder()
    recorder.on_event(_event('leak_detected', incident_id='run-1-spill-2',
                             event_utc=T1), T1)
    recorder.on_event(_event('leak_finished', incident_id='run-1-spill-2',
                             result='failed', failure_code='HOLD',
                             event_utc=T2), T2)
    values = _take(recorder)[0][1]
    assert values['result'] == 'failed' and values['failure_code'] == 'HOLD'
    assert values['zone'] == 'run-1-spill-2'


def test_replay_of_finished_events_is_ignored(tmp_path: Path) -> None:
    """같은 식별자의 재전송(사건·작업)은 레코더와 저장소에서 모두 거른다."""
    db_path = tmp_path / 'history.sqlite'
    with closing(sqlite3.connect(db_path)) as connection:
        store = HistoryStore(connection)
        store.apply_schema()
        recorder = HistoryRecorder()
        events = [
            _event('leak_detected', incident_id='run-1-spill-1', zone='N_1',
                   event_utc=T1),
            _event('leak_finished', incident_id='run-1-spill-1',
                   result='success', event_utc=T2),
        ]
        for event in events:
            recorder.on_event(event, T2)
        _apply_all(store, recorder)
        # 같은 사건의 재전송: 레코더가 무시하고 저장소에도 변화가 없다.
        for event in events:
            recorder.on_event(event, T3)
        assert _take(recorder) == []
        result = store.record_leak_event('run-1-spill-1', 'N_1', T1, T2,
                                         'success')
        assert (result.success, result.code) == (True, CODE_DUPLICATE)


def test_save_then_requery_roundtrip_on_temp_sqlite(tmp_path: Path) -> None:
    """임시 SQLite에 저장한 이력을 기존 조회 경로(handle_history_request)로 읽는다."""
    db_path = tmp_path / 'history.sqlite'
    with closing(sqlite3.connect(db_path)) as connection:
        store = HistoryStore(connection)
        store.apply_schema()
        recorder = HistoryRecorder()
        for event in (
            _event('task_started', task_id='run-1/N_1/1',
                   task_type='tank_transport', event_utc=T1),
            _event('leak_detected', incident_id='run-1-spill-1', zone='N_1',
                   event_utc=T1),
            _event('leak_finished', incident_id='run-1-spill-1',
                   result='success', event_utc=T3),
            _event('task_finished', task_id='run-1/N_1/1',
                   task_type='tank_transport', result='success', event_utc=T4),
        ):
            recorder.on_event(event, T4)
        _apply_all(store, recorder)
    with closing(sqlite3.connect(db_path)) as connection:
        rows = handle_history_request(HistoryStore(connection), {})
        assert rows['success'] and len(rows['records']) == 2
        kinds = {row['type'] for row in rows['records']}
        assert kinds == {'누출', '작업'}
    # 같은 db_path를 다시 열어 저장소 기본키 중복을 확인한다(복합 task_id).
    with closing(sqlite3.connect(db_path)) as connection2:
        store2 = HistoryStore(connection2)
        result = store2.record_task('run-1/run-1/N_1/1', 'tank_transport',
                                    T1, T4, 'success')
        assert (result.success, result.code) == (True, CODE_DUPLICATE)


def test_stage_buffer_dedupes_same_stage_and_stamp() -> None:
    """같은 단계와 시각의 중복 버퍼는 제거되고, 다른 실행은 별도 사건이다."""
    recorder = HistoryRecorder()
    recorder.on_event(_event('leak_detected', incident_id='run-1-spill-1',
                             zone='N_1', event_utc=T1), T1)
    recorder.on_event(_event('leak_stage', incident_id='run-1-spill-1',
                             stage='ISOLATING', event_utc=T2), T2)
    # 같은 단계·같은 시각 재전송은 버퍼에서 제거된다.
    recorder.on_event(_event('leak_stage', incident_id='run-1-spill-1',
                             stage='ISOLATING', event_utc=T2), T2)
    recorder.on_event(_event('leak_stage', incident_id='run-1-spill-1',
                             stage='CLEANING', event_utc=T3), T3)
    recorder.on_event(_event('leak_finished', incident_id='run-1-spill-1',
                             result='success', event_utc=T4), T4)
    stages = [values['stage'] for name, values in _take(recorder)
              if name == 'stage']
    assert stages == ['유출 감지', 'ISOLATING', 'CLEANING']


def test_same_task_id_in_other_runs_does_not_collide(tmp_path: Path) -> None:
    """다른 실행의 같은 작업 번호는 복합 task_id로 충돌 없이 각각 저장된다."""
    db_path = tmp_path / 'history.sqlite'
    with closing(sqlite3.connect(db_path)) as connection:
        store = HistoryStore(connection)
        store.apply_schema()
        recorder = HistoryRecorder()
        for run_id, ended in (('run-1', T2), ('run-2', T4)):
            recorder.on_event(_event('task_started', run_id=run_id,
                                     task_id='N_1/1', task_type='tank_transport',
                                     event_utc=T1), T1)
            recorder.on_event(_event('task_finished', run_id=run_id,
                                     task_id='N_1/1', task_type='tank_transport',
                                     result='success', event_utc=ended), ended)
        for name, values in recorder.queue.take():
            ok, message = apply_command(store, name, values)
            assert ok, message
        rows = store.query_history(HistoryQuery())
    assert len(rows) == 2


def test_missing_event_utc_falls_back_to_save_stamp() -> None:
    """event_utc가 없으면 노드의 저장 시각으로 시작·종료를 채운다."""
    recorder = HistoryRecorder()
    recorder.on_event({'kind': 'task_started', 'run_id': 'r', 'task_id': 't'},
                      S1)
    recorder.on_event({'kind': 'task_finished', 'run_id': 'r', 'task_id': 't',
                       'result': 'success'}, S2)
    values = _take(recorder)[0][1]
    assert values['started_at'] == S1 and values['ended_at'] == S2


def test_unknown_or_malformed_events_are_ignored(tmp_path: Path) -> None:
    """모르는 종류와 식별자 없는 이벤트는 명령으로 바뀌지 않는다."""
    recorder = HistoryRecorder()
    recorder.on_event({'kind': 'mystery', 'run_id': 'r'}, T1)
    recorder.on_event({'kind': 'task_finished', 'run_id': 'r'}, T1)
    recorder.on_event({'kind': 'leak_finished', 'run_id': 'r'}, T1)
    assert _take(recorder) == []


def test_write_queue_drops_oldest_on_overflow() -> None:
    """대기줄이 넘치면 가장 오래된 명령을 버리고 횟수를 센다(타임아웃 보호)."""
    queue = WriteQueue(max_size=2)
    assert queue.push('stage', {'a': 1})
    assert queue.push('stage', {'a': 2})
    assert not queue.push('stage', {'a': 3})
    assert queue.dropped == 1
    assert [values['a'] for _, values in queue.take()] == [2, 3]


def test_apply_rejects_unknown_command_and_bad_values(tmp_path: Path) -> None:
    """모르는 명령과 비정상 값은 저장하지 않고 사유를 반환한다."""
    with closing(sqlite3.connect(tmp_path / 'history.sqlite')) as connection:
        store = HistoryStore(connection)
        store.apply_schema()
        ok, message = apply_command(store, 'mystery', {})
        assert not ok and '알 수 없는 쓰기 명령' in message
        ok, message = apply_command(store, 'task', {'task_id': ''})
        assert not ok and '값 오류' in message
        assert store.query_history(HistoryQuery()) == []


def test_node_parses_history_event_json(tmp_path: Path) -> None:
    """노드가 받는 std_msgs/String JSON 형식을 레코더 입력으로 되돌린다."""
    payload = json.dumps({'kind': 'leak_detected', 'run_id': 'run-1',
                          'incident_id': 'run-1-spill-1', 'zone': 'N_1',
                          'event_utc': T1})
    event = json.loads(payload)
    recorder = HistoryRecorder()
    recorder.on_event(event, T1)
    recorder.on_event({'kind': 'leak_finished', 'run_id': 'run-1',
                       'incident_id': 'run-1-spill-1', 'result': 'success',
                       'event_utc': T2}, T2)
    names = [name for name, _ in _take(recorder)]
    assert names[0] == 'leak' and 'stage' in names


T1 = '2026-12-16T00:00:01.000Z'
T2 = '2026-12-16T00:00:02.000Z'
T3 = '2026-12-16T00:00:03.000Z'
T4 = '2026-12-16T00:00:04.000Z'
T5 = '2026-12-16T00:00:05.000Z'
S1 = '2026-12-16T00:00:10.000Z'
S2 = '2026-12-16T00:00:11.000Z'
