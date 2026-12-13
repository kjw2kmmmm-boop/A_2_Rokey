"""
SQLite adapter for the reused history schema (PKG-07, no ROS).

This module connects the reused ``db/schema.sql`` to the reused frontend
history response shape. It does not define ROS message, service or topic
names, it is not a ROS node, and it does not change the schema. A future
``db_node`` can call it after the real event topic/service contract is
agreed.

Write rules follow ``db.md`` requirements 1-12: writes are parameterized,
several tables changed for one request share a transaction, results are
stored once when an action ends, times are UTC ISO-8601, and every failure
is returned explicitly instead of raising for expected input errors.
"""
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path
import sqlite3
from typing import Dict, List, Optional, Sequence

RESULT_SUCCESS = 'success'
RESULT_FAILED = 'failed'
RESULT_VALUES = (RESULT_SUCCESS, RESULT_FAILED)

VALVE_TYPES = ('lever', 'handwheel')
VALVE_ACTIONS = ('open', 'close')
FAULT_TYPES = ('estop', 'error')

CATEGORY_LEAK = 'leak'
CATEGORY_TASK = 'task'
CATEGORY_VALVE = 'valve'
CATEGORY_FAULT = 'fault'
CATEGORY_VALUES = (CATEGORY_LEAK, CATEGORY_TASK, CATEGORY_VALVE,
                   CATEGORY_FAULT)
HISTORY_MAX_RECORDS = 100
_HISTORY_DISPLAY_TYPES = {
    CATEGORY_LEAK: '누출', CATEGORY_TASK: '작업',
    CATEGORY_VALVE: '밸브', CATEGORY_FAULT: '에러',
}

CODE_RECORDED = 'RECORDED'
CODE_DUPLICATE = 'DUPLICATE'
CODE_CONFLICT = 'EVENT_ID_CONFLICT'
CODE_INVALID_INPUT = 'INVALID_INPUT'
CODE_NOT_FOUND = 'NOT_FOUND'

_UTC = timezone.utc
_DATE_FORMAT = '%Y-%m-%d'
_TIME_FORMAT = '%Y-%m-%dT%H:%M:%S.%fZ'
_END_OF_DAY = timedelta(days=1) - timedelta(microseconds=1)

_UNION_QUERY = """
SELECT completed_at AS time, zone, 'leak' AS category, result,
       1 AS sort_order
  FROM leak_events
UNION ALL
SELECT ended_at AS time, NULL AS zone, 'task' AS category, result,
       2 AS sort_order
  FROM tasks
UNION ALL
SELECT ended_at AS time, NULL AS zone, 'valve' AS category, result,
       3 AS sort_order
  FROM valve_operations
UNION ALL
SELECT occurred_at AS time, NULL AS zone, 'fault' AS category, fault_type,
       4 AS sort_order
  FROM robot_faults
"""


@dataclass(frozen=True)
class StoreResult:
    """Explicit outcome of one history-store request."""

    success: bool
    code: str
    message: str


@dataclass(frozen=True)
class HistoryRecord:
    """
    One history row shared by the DB layer and the frontend adapter.

    :param time: UTC ISO-8601 timestamp.
    :param zone: storage bay id for leak rows, otherwise ``None``.
    :param category: one of ``leak``, ``task``, ``valve``, ``fault``.
    :param result: stored result text; fault rows carry the fault type
        because the reused schema has no result column for faults.
    """

    time: str
    zone: Optional[str]
    category: str
    result: str


@dataclass
class HistoryQuery:
    """Filter for the frontend history request (``db.md`` requirement 8)."""

    from_time: Optional[str] = None
    to_time: Optional[str] = None
    zone: Optional[str] = None
    category: Optional[str] = None

    def __post_init__(self) -> None:
        """Validate and normalize the optional filter values."""
        if self.from_time is not None:
            self.from_time = _bound_to_utc(self.from_time, end_of_day=False)
        if self.to_time is not None:
            self.to_time = _bound_to_utc(self.to_time, end_of_day=True)
        if (self.from_time is not None and self.to_time is not None
                and self.from_time > self.to_time):
            raise ValueError('from_time must not be after to_time')
        if self.zone is not None:
            self.zone = _required_text(self.zone, 'zone')
        if self.category is not None and self.category not in CATEGORY_VALUES:
            raise ValueError(
                f'category must be one of {CATEGORY_VALUES}: '
                f'{self.category!r}')


# The reused frontend history filter (frontend/js/views/history.js) offers
# '누출', '주입', '청소', '적재'. Only '누출' has a category in the reused schema;
# the other labels have no agreed task_type mapping yet, so they are rejected
# explicitly instead of being guessed.
UI_TYPE_TO_CATEGORY = {'누출': CATEGORY_LEAK}


def history_query_from_ui_request(request: Dict[str, object]) -> HistoryQuery:
    """
    Convert the reused frontend request to a ``HistoryQuery``.

    The frontend sends ``{from, to, zone, type}`` where an empty string means
    "no filter" and dates are ``YYYY-MM-DD``. This is a provisional bridge:
    the real ROS service request fields are not agreed yet.

    :param request: dict with optional ``from``, ``to``, ``zone``, ``type``.
    :return: validated query.
    :raises ValueError: for an unknown/unmapped event type or invalid dates.
    """
    if not isinstance(request, dict):
        raise ValueError(f'request must be a dict: {request!r}')

    def _value(key: str) -> Optional[str]:
        value = request.get(key)
        if value is None or value == '':
            return None
        if not isinstance(value, str):
            raise ValueError(f'{key} must be a string: {value!r}')
        return value

    ui_type = _value('type')
    category = None
    if ui_type is not None:
        if ui_type not in UI_TYPE_TO_CATEGORY:
            raise ValueError(
                f'event type has no agreed DB category yet: {ui_type!r}')
        category = UI_TYPE_TO_CATEGORY[ui_type]
    return HistoryQuery(from_time=_value('from'), to_time=_value('to'),
                        zone=_value('zone'), category=category)


def default_schema_path() -> Path:
    """
    Return the repository ``db/schema.sql`` path.

    The schema is not installed as package data yet, so callers embedding
    this module in a ROS install must pass the deployed path explicitly.
    """
    return Path(__file__).resolve().parents[4] / 'db' / 'schema.sql'


def _required_text(value: object, field: str) -> str:
    """Return a non-empty string or raise ValueError."""
    if not isinstance(value, str) or value.strip() == '':
        raise ValueError(f'{field} must be a non-empty string: {value!r}')
    return value


def _optional_text(value: object, field: str) -> Optional[str]:
    """Return ``None`` or a non-empty string."""
    if value is None:
        return None
    return _required_text(value, field)


def _canonical_utc(value: object, field: str) -> str:
    """
    Parse a UTC ISO-8601 timestamp and return a canonical string.

    :raises ValueError: when the value does not end in ``Z`` or is not UTC.
    """
    if not isinstance(value, str) or not value.endswith('Z'):
        raise ValueError(
            f'{field} must be UTC ISO-8601 ending in Z: {value!r}')
    try:
        parsed = datetime.fromisoformat(value[:-1] + '+00:00')
    except ValueError as error:
        raise ValueError(f'{field} is not ISO-8601: {value!r}') from error
    if parsed.utcoffset() != timedelta(0):
        raise ValueError(f'{field} must be UTC: {value!r}')
    return parsed.astimezone(_UTC).strftime(_TIME_FORMAT)


def _bound_to_utc(value: object, end_of_day: bool) -> str:
    """Normalize a UTC timestamp or a ``YYYY-MM-DD`` date filter bound."""
    text = _required_text(value, 'date filter')
    if len(text) == 10:
        try:
            day = datetime.strptime(text, _DATE_FORMAT).replace(tzinfo=_UTC)
        except ValueError as error:
            raise ValueError(f'date filter is not ISO-8601: {value!r}') \
                from error
        if end_of_day:
            day += _END_OF_DAY
        return day.strftime(_TIME_FORMAT)
    return _canonical_utc(text, 'date filter')


def _validate_result(result: object, failure_code: object) -> None:
    """Enforce the success/failure-code rule shared by the schema CHECKs."""
    if result not in RESULT_VALUES:
        raise ValueError(f'result must be one of {RESULT_VALUES}: {result!r}')
    if result == RESULT_SUCCESS:
        if failure_code is not None:
            raise ValueError('successful result must not have failure_code')
        return
    _required_text(failure_code, 'failure_code')


def _ok(code: str, message: str) -> StoreResult:
    """Build a successful store result."""
    return StoreResult(True, code, message)


def _fail(code: str, message: str) -> StoreResult:
    """Build an explicit failed store result."""
    return StoreResult(False, code, message)


class HistoryStore:
    """
    Reused-schema store on a caller-owned SQLite connection.

    The caller sets ``PRAGMA foreign_keys`` and owns reconnect/retry policy.
    The store keeps only the connection reference and never reads the clock.
    """

    def __init__(self, connection: sqlite3.Connection,
                 schema_path: Optional[Path] = None) -> None:
        """
        Create a store.

        :param connection: open SQLite connection.
        :param schema_path: reused ``db/schema.sql``; the repository path is
            used when omitted.
        """
        self._connection = connection
        self._schema_path = Path(schema_path) if schema_path is not None \
            else default_schema_path()

    def apply_schema(self) -> None:
        """
        Apply the reused schema idempotently.

        :raises FileNotFoundError: when the schema file is missing.
        :raises sqlite3.Error: when SQLite rejects the schema.
        """
        text = self._schema_path.read_text(encoding='utf-8')
        self._connection.executescript(text)

    # ---- writes ---------------------------------------------------------
    def record_leak_event(self, leak_id: str, zone: str, detected_at: str,
                          completed_at: str, result: str,
                          failure_code: Optional[str] = None) -> StoreResult:
        """Record one finished leak response (``leak_events``)."""
        values = {
            'leak_id': _required_text(leak_id, 'leak_id'),
            'zone': _required_text(zone, 'zone'),
            'detected_at': _canonical_utc(detected_at, 'detected_at'),
            'completed_at': _canonical_utc(completed_at, 'completed_at'),
            'result': result,
            'failure_code': failure_code,
        }
        _validate_result(result, failure_code)
        if values['completed_at'] < values['detected_at']:
            raise ValueError('completed_at must not be before detected_at')
        return self._record_unique('leak_events', 'leak_id', values)

    def record_task(self, task_id: str, task_type: str, started_at: str,
                    ended_at: str, result: str,
                    failure_code: Optional[str] = None) -> StoreResult:
        """Record one finished task (``tasks``)."""
        values = {
            'task_id': _required_text(task_id, 'task_id'),
            'task_type': _required_text(task_type, 'task_type'),
            'started_at': _canonical_utc(started_at, 'started_at'),
            'ended_at': _canonical_utc(ended_at, 'ended_at'),
            'result': result,
            'failure_code': failure_code,
        }
        _validate_result(result, failure_code)
        if values['ended_at'] < values['started_at']:
            raise ValueError('ended_at must not be before started_at')
        return self._record_unique('tasks', 'task_id', values)

    def record_leak_stage(self, leak_id: str, stage: str,
                          occurred_at: str) -> StoreResult:
        """Record one leak-response stage time (``leak_stage_logs``)."""
        values = {
            'leak_id': _required_text(leak_id, 'leak_id'),
            'stage': _required_text(stage, 'stage'),
            'occurred_at': _canonical_utc(occurred_at, 'occurred_at'),
        }
        return self._record_log('leak_stage_logs', values)

    def record_task_interruption(self, task_id: str, leak_id: str,
                                 resumed_at: Optional[str] = None
                                 ) -> StoreResult:
        """Record a task interrupted by a leak (``task_interruptions``)."""
        values = {
            'task_id': _required_text(task_id, 'task_id'),
            'leak_id': _required_text(leak_id, 'leak_id'),
            'resumed_at': None if resumed_at is None
            else _canonical_utc(resumed_at, 'resumed_at'),
        }
        return self._record_log('task_interruptions', values)

    def record_task_resume(self, task_id: str, leak_id: str,
                           resumed_at: str) -> StoreResult:
        """Set ``resumed_at`` on the oldest open interruption of a task."""
        task = _required_text(task_id, 'task_id')
        leak = _required_text(leak_id, 'leak_id')
        stamp = _canonical_utc(resumed_at, 'resumed_at')
        with self._connection:
            row = self._connection.execute(
                'SELECT id FROM task_interruptions '
                'WHERE task_id = ? AND leak_id = ? AND resumed_at IS NULL '
                'ORDER BY id LIMIT 1', (task, leak)).fetchone()
            if row is None:
                return _fail(
                    CODE_NOT_FOUND,
                    f'[task={task}][leak={leak}] open interruption not found')
            self._connection.execute(
                'UPDATE task_interruptions SET resumed_at = ? WHERE id = ?',
                (stamp, row[0]))
        return _ok(CODE_RECORDED,
                   f'[task={task}][leak={leak}] resumed')

    def record_valve_operation(self, task_id: str, valve_id: str,
                               valve_type: str, action: str, result: str,
                               started_at: str, ended_at: str,
                               failure_code: Optional[str] = None,
                               message: Optional[str] = None) -> StoreResult:
        """Record one valve open/close attempt (``valve_operations``)."""
        if valve_type not in VALVE_TYPES:
            raise ValueError(
                f'valve_type must be one of {VALVE_TYPES}: {valve_type!r}')
        if action not in VALVE_ACTIONS:
            raise ValueError(
                f'action must be one of {VALVE_ACTIONS}: {action!r}')
        _validate_result(result, failure_code)
        values = {
            'task_id': _required_text(task_id, 'task_id'),
            'valve_id': _required_text(valve_id, 'valve_id'),
            'valve_type': valve_type,
            'action': action,
            'result': result,
            'failure_code': failure_code,
            'started_at': _canonical_utc(started_at, 'started_at'),
            'ended_at': _canonical_utc(ended_at, 'ended_at'),
            'message': _optional_text(message, 'message'),
        }
        if values['ended_at'] < values['started_at']:
            raise ValueError('ended_at must not be before started_at')
        return self._record_log('valve_operations', values)

    def record_robot_fault(self, robot_id: str, fault_type: str,
                           occurred_at: str,
                           task_id: Optional[str] = None) -> StoreResult:
        """Record an emergency stop or robot error (``robot_faults``)."""
        if fault_type not in FAULT_TYPES:
            raise ValueError(
                f'fault_type must be one of {FAULT_TYPES}: {fault_type!r}')
        values = {
            'robot_id': _required_text(robot_id, 'robot_id'),
            'fault_type': fault_type,
            'task_id': _optional_text(task_id, 'task_id'),
            'occurred_at': _canonical_utc(occurred_at, 'occurred_at'),
        }
        return self._record_log('robot_faults', values)

    def _record_unique(self, table: str, key_column: str,
                       values: Dict[str, object]) -> StoreResult:
        """Insert a keyed row once; replaying it is a duplicate or conflict."""
        key = values[key_column]
        columns = ', '.join(values)
        with self._connection:
            existing = self._connection.execute(
                f'SELECT {columns} FROM {table} WHERE {key_column} = ?', (key,)
            ).fetchone()
            if existing is not None:
                stored = dict(zip(values, existing))
                if stored == values:
                    return _ok(CODE_DUPLICATE,
                               f'[id={key}] duplicate ignored')
                return _fail(
                    CODE_CONFLICT,
                    f'[id={key}] id already used by a different row')
            placeholders = ', '.join('?' for _ in values)
            self._connection.execute(
                f'INSERT INTO {table} ({columns}) VALUES ({placeholders})',
                tuple(values.values()))
        return _ok(CODE_RECORDED, f'[id={key}] stored')

    def _record_log(self, table: str,
                    values: Dict[str, object]) -> StoreResult:
        """Insert an unkeyed log row once; an exact replay is a duplicate."""
        conditions = ' AND '.join(f'{column} IS ?' for column in values)
        with self._connection:
            existing = self._connection.execute(
                f'SELECT 1 FROM {table} WHERE {conditions}', tuple(values.values())
            ).fetchone()
            if existing is not None:
                return _ok(CODE_DUPLICATE, f'[{table}] duplicate ignored')
            columns = ', '.join(values)
            placeholders = ', '.join('?' for _ in values)
            self._connection.execute(
                f'INSERT INTO {table} ({columns}) VALUES ({placeholders})',
                tuple(values.values()))
        return _ok(CODE_RECORDED, f'[{table}] stored')

    # ---- reads ----------------------------------------------------------
    def query_history(self, query: HistoryQuery) -> List[HistoryRecord]:
        """
        Read history rows in the reused frontend response shape.

        Return at most 100 rows, newest first. A zone filter applies to leak rows only,
        matching ``db.md`` requirement 8; task/valve/fault rows have no zone
        in the reused schema.
        """
        conditions: List[str] = []
        params: List[object] = []
        if query.from_time is not None:
            conditions.append('time >= ?')
            params.append(query.from_time)
        if query.to_time is not None:
            conditions.append('time <= ?')
            params.append(query.to_time)
        if query.zone is not None:
            conditions.append('zone = ?')
            params.append(query.zone)
        if query.category is not None:
            conditions.append('category = ?')
            params.append(query.category)
        where = f" WHERE {' AND '.join(conditions)}" if conditions else ''
        sql = ('SELECT time, zone, category, result FROM ('
               + _UNION_QUERY + ')' + where
               + ' ORDER BY time DESC, sort_order ASC LIMIT ?')
        rows = self._connection.execute(sql, (*params, HISTORY_MAX_RECORDS)).fetchall()
        return [HistoryRecord(row[0], row[1], row[2], row[3])
                for row in rows]

    def average_leak_response(self) -> List[Dict[str, object]]:
        """Return leak response time per zone (``db.md`` requirement 1)."""
        cursor = self._connection.execute(
            'SELECT zone, COUNT(*) AS count, '
            'AVG((julianday(completed_at) - julianday(detected_at)) '
            '* 86400.0) AS average_seconds '
            'FROM leak_events GROUP BY zone ORDER BY zone')
        return _dict_rows(cursor)

    def valve_statistics(self) -> List[Dict[str, object]]:
        """Return valve success rate and mean duration (requirement 6)."""
        cursor = self._connection.execute(
            'SELECT valve_type, valve_id, COUNT(*) AS attempts, '
            "SUM(CASE WHEN result = 'success' THEN 1 ELSE 0 END) AS successes, "
            'AVG((julianday(ended_at) - julianday(started_at)) * 86400.0) '
            'AS average_seconds '
            'FROM valve_operations GROUP BY valve_type, valve_id '
            'ORDER BY valve_type, valve_id')
        return _dict_rows(cursor)


def _dict_rows(cursor: sqlite3.Cursor) -> List[Dict[str, object]]:
    """Return all cursor rows as dicts without changing row_factory."""
    names = [column[0] for column in cursor.description]
    return [dict(zip(names, row)) for row in cursor.fetchall()]


def build_history_response(records: Sequence[HistoryRecord]
                           ) -> Dict[str, List[Dict[str, str]]]:
    """
    Convert store rows to a provisional DB-to-UI interchange dict.

    The reusable categories stay as ``leak``/``task``/``valve``/``fault``;
    ``frontend/js/history_bridge.js`` adds the Korean display labels. The ROS
    service type/name that will carry this dict is still undecided, so this
    function does not create any ROS interface.
    """
    return {'records': [{
        'time': record.time,
        'zone': record.zone if record.zone is not None else '-',
        'category': record.category,
        'result': record.result,
    } for record in records]}


def handle_history_request(store: HistoryStore,
                           request: Dict[str, object]) -> Dict[str, object]:
    """기존 화면의 조회 요청을 처리하고 ROS 전송 전 응답을 구성한다."""
    try:
        query = history_query_from_ui_request(request)
    except ValueError as error:
        return {'success': False, 'message': str(error), 'records': []}
    try:
        records = store.query_history(query)
    except sqlite3.Error:
        return {'success': False, 'message': '이력을 조회하지 못했습니다.', 'records': []}
    return {'success': True, 'message': '', 'records': [{
        'time': record.time,
        'zone': record.zone if record.zone is not None else '-',
        'type': _HISTORY_DISPLAY_TYPES[record.category],
        'result': record.result,
    } for record in records]}
