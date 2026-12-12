-- A_2_Rokey 이력 DB 스키마 (v1)
-- 요구사항: 루트 db.md 1~12번. 각 테이블 위에 대응하는 요구사항 번호를 적었다.
--
-- 공통 규칙
--   * 쓰기는 db_node만 한다. 로봇 제어와 누출 대응은 이 DB를 거치지 않는다 (12번).
--   * 시각은 UTC ISO 8601 문자열로 저장한다. 예: '2026-12-11T08:30:15.123Z' (11번)
--   * 결과는 액션이 끝날 때 한 번만 저장한다. 값은 'success' 또는 'failed'만 쓴다 (10번).
--     실패면 failure_code가 반드시 있고, 성공이면 비어 있다.
--     취소와 비상정지는 failed로 저장하고 코드(CANCELED, EMERGENCY_STOP)로 구분한다.
--   * leak_id, task_id는 발행하는 노드(task_manager)가 정해서 토픽에 넣는다. 형식이 정해지지 않아 TEXT로 둔다.
--
-- 외래키(REFERENCES)
--   관계를 보여주려고 적었지만 db_node는 외래키 검사를 켜지 않는다 (SQLite 기본값은 꺼짐).
--   단계 기록(leak_stage_logs)과 중단 기록(task_interruptions)이 부모 행(leak_events, tasks)보다
--   먼저 저장되기 때문이다. 부모 행은 액션이 끝날 때 저장된다.
--
-- DB 종류
--   SQLite 기준으로 확인했다. 표준 SQL만 썼지만, 다음 두 가지는 다른 DB에서 바꿔야 한다.
--     - INTEGER PRIMARY KEY 자동 증가 (MySQL은 AUTO_INCREMENT)
--     - CREATE INDEX IF NOT EXISTS (MySQL은 지원하지 않음)
--
-- 값이 아직 정해지지 않은 컬럼(zone, stage, task_type, failure_code, robot_id)에는 CHECK를 걸지 않았다.
-- 값이 정해지면 CHECK를 추가할지 정한다.


-- 누출 1건 (1, 8, 10번)
CREATE TABLE IF NOT EXISTS leak_events (
    leak_id       TEXT PRIMARY KEY,
    zone          TEXT NOT NULL,              -- 저장 칸, 예: 'N1' ~ 'S5'
    detected_at   TEXT NOT NULL,              -- 감지 시각 (UTC)
    completed_at  TEXT NOT NULL,              -- 대응 종료 시각 (UTC), 실패해도 종료 시각을 넣는다
    result        TEXT NOT NULL CHECK (result IN ('success', 'failed')),
    failure_code  TEXT,
    CHECK ((result = 'success' AND failure_code IS NULL)
        OR (result = 'failed' AND failure_code IS NOT NULL))
);
CREATE INDEX IF NOT EXISTS idx_leak_events_detected_at ON leak_events (detected_at);
CREATE INDEX IF NOT EXISTS idx_leak_events_zone ON leak_events (zone);


-- 누출 대응 단계별 시각 (2번). 단계 이름은 대응 절차가 정해지면 확정한다.
CREATE TABLE IF NOT EXISTS leak_stage_logs (
    id           INTEGER PRIMARY KEY,
    leak_id      TEXT NOT NULL REFERENCES leak_events (leak_id),
    stage        TEXT NOT NULL,
    occurred_at  TEXT NOT NULL                -- UTC
);
CREATE INDEX IF NOT EXISTS idx_leak_stage_logs_leak_id ON leak_stage_logs (leak_id);


-- 작업 1건 (3, 8, 10번)
-- task_type 임시 값: 'leak_response', 'waste_fill', 'tank_transport', 'patrol'
CREATE TABLE IF NOT EXISTS tasks (
    task_id       TEXT PRIMARY KEY,
    task_type     TEXT NOT NULL,
    started_at    TEXT NOT NULL,              -- UTC
    ended_at      TEXT NOT NULL,              -- UTC
    result        TEXT NOT NULL CHECK (result IN ('success', 'failed')),
    failure_code  TEXT,
    CHECK ((result = 'success' AND failure_code IS NULL)
        OR (result = 'failed' AND failure_code IS NOT NULL))
);
CREATE INDEX IF NOT EXISTS idx_tasks_started_at ON tasks (started_at);
CREATE INDEX IF NOT EXISTS idx_tasks_task_type ON tasks (task_type);


-- 누출 때문에 중단된 작업 (4번)
-- 중단 시각은 따로 두지 않는다. 원인 누출의 leak_events.detected_at과 같다.
-- resumed_at이 NULL이면 재개하지 않은 것이다 (재검사 실패 등).
CREATE TABLE IF NOT EXISTS task_interruptions (
    id          INTEGER PRIMARY KEY,
    task_id     TEXT NOT NULL REFERENCES tasks (task_id),
    leak_id     TEXT NOT NULL REFERENCES leak_events (leak_id),
    resumed_at  TEXT                          -- UTC
);
CREATE INDEX IF NOT EXISTS idx_task_interruptions_task_id ON task_interruptions (task_id);
CREATE INDEX IF NOT EXISTS idx_task_interruptions_leak_id ON task_interruptions (leak_id);


-- 밸브 열기/닫기 시도 1번 (5, 6, 10번). 실패한 시도도 모두 남긴다.
CREATE TABLE IF NOT EXISTS valve_operations (
    id            INTEGER PRIMARY KEY,
    task_id       TEXT NOT NULL REFERENCES tasks (task_id),
    valve_id      TEXT NOT NULL,
    valve_type    TEXT NOT NULL CHECK (valve_type IN ('lever', 'handwheel')),
    action        TEXT NOT NULL CHECK (action IN ('open', 'close')),
    result        TEXT NOT NULL CHECK (result IN ('success', 'failed')),
    failure_code  TEXT,
    started_at    TEXT NOT NULL,              -- UTC
    ended_at      TEXT NOT NULL,              -- UTC
    message       TEXT,                       -- 선택, 실패 상황 설명
    CHECK ((result = 'success' AND failure_code IS NULL)
        OR (result = 'failed' AND failure_code IS NOT NULL))
);
CREATE INDEX IF NOT EXISTS idx_valve_operations_task_id ON valve_operations (task_id);
CREATE INDEX IF NOT EXISTS idx_valve_operations_valve_id ON valve_operations (valve_id);
CREATE INDEX IF NOT EXISTS idx_valve_operations_started_at ON valve_operations (started_at);


-- 비상정지, 로봇 에러 (7번)
-- task_id는 작업 중이 아닐 때 일어나면 NULL이다.
CREATE TABLE IF NOT EXISTS robot_faults (
    id           INTEGER PRIMARY KEY,
    robot_id     TEXT NOT NULL,               -- 지게차 / 모바일 매니퓰레이터, 이름은 팀 namespace를 따른다
    fault_type   TEXT NOT NULL CHECK (fault_type IN ('estop', 'error')),
    task_id      TEXT REFERENCES tasks (task_id),
    occurred_at  TEXT NOT NULL                -- UTC
);
CREATE INDEX IF NOT EXISTS idx_robot_faults_occurred_at ON robot_faults (occurred_at);
