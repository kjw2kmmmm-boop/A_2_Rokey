"""TM 기록 이벤트를 기존 이력 DB에 기록하는 노드(db_node 역할).

구독: /task_manager/history_event (std_msgs/String, JSON — 총괄 합의 계약).
콜백은 이벤트를 해석해 대기줄에 넣고 즉시 반환하므로 제어 콜백을 DB 작업으로
막지 않는다. 타이머에서 대기줄을 비우며, 저장 실패는 error 로그로 남기고 해당
명령은 버린다. db_path 파라미터는 조회 노드(history_query)와 같은 이름·값을
쓴다. 스키마는 기존 db/schema.sql을 그대로 쓴다.
"""

import json
import sqlite3
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String
from solvent.history.history_apply import apply_command
from solvent.history.history_recorder import HISTORY_EVENT_TOPIC
from solvent.history.history_recorder import HistoryRecorder
from solvent.history.history_recorder import WriteQueue
from solvent.history.history_store import HistoryStore


def _utc_now() -> str:
    """이벤트 수신 시각을 UTC ISO-8601 문자열로 만든다(db.md 11번).

    시뮬레이션 시간(use_sim_time)과 무관한 벽시계 UTC를 쓴다.
    """
    from datetime import datetime, timezone
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


class HistoryWriteNode(Node):
    """같은 db_path의 기존 DB에 TM 기록 이벤트를 적용한다."""

    def __init__(self) -> None:
        super().__init__('history_write')
        self.declare_parameter('db_path', '')
        self.declare_parameter('queue_max', 200)
        self.declare_parameter('flush_period_sec', 0.5)
        self.declare_parameter('db_timeout_sec', 2.0)
        queue_max = int(self.get_parameter('queue_max').value)
        self.recorder = HistoryRecorder(WriteQueue(queue_max))
        self.db_path = ''
        self._connection = None
        self.create_subscription(String, HISTORY_EVENT_TOPIC,
                                 self._on_event, 10)
        period = float(self.get_parameter('flush_period_sec').value)
        self.create_timer(period, self._flush, clock=Clock(clock_type=ClockType.STEADY_TIME))

    # ---- 구독 콜백(비막힘) ------------------------------------------------------
    def _on_event(self, msg: String) -> None:
        """콜백은 JSON을 해석해 대기줄에 넣고 즉시 반환한다(DB 입출력 없음)."""
        try:
            event = json.loads(msg.data)
        except (TypeError, ValueError) as error:
            self.get_logger().error(f'기록 이벤트 JSON 해석 실패: {error}')
            return
        if not isinstance(event, dict):
            self.get_logger().error('기록 이벤트는 JSON 객체여야 합니다.')
            return
        dropped = self.recorder.queue.dropped
        self.recorder.on_event(event, _utc_now())
        if self.recorder.queue.dropped > dropped:
            self.get_logger().error('이력 대기줄이 가득 차 오래된 기록을 폐기했습니다.')

    # ---- 대기줄 비우기 ----------------------------------------------------------
    def _store(self) -> HistoryStore:
        """기존 DB 연결을 유지하고, 실패하면 다시 연다."""
        db_path = str(self.get_parameter('db_path').value or '')
        if not db_path:
            raise RuntimeError('db_path에 기존 SQLite DB 경로를 지정해 주세요.')
        timeout = float(self.get_parameter('db_timeout_sec').value)
        if self._connection is None or self.db_path != db_path:
            if self._connection is not None:
                self._connection.close()
                self._connection = None
            initialize = not Path(db_path).exists()
            connection = sqlite3.connect(db_path, timeout=timeout)
            try:
                connection.execute('PRAGMA foreign_keys = ON')
                if initialize:
                    HistoryStore(connection).apply_schema()
            except (OSError, sqlite3.Error):
                connection.close()
                raise
            self.db_path = db_path
            self._connection = connection
        return HistoryStore(self._connection)

    def _flush(self) -> None:
        """대기줄의 쓰기 명령을 적용한다. 실패는 error 로그로 남긴다."""
        commands = self.recorder.queue.take()
        if not commands:
            return
        try:
            store = self._store()
        except (OSError, sqlite3.Error, RuntimeError) as error:
            self.get_logger().error(
                f'이력 DB 접근 실패, 명령 {len(commands)}건 폐기: {error}')
            return
        for name, values in commands:
            try:
                ok, message = apply_command(store, name, values)
            except sqlite3.Error as error:
                self.get_logger().error(f'이력 저장 실패({name}): {error}')
                continue
            if not ok:
                self.get_logger().error(f'이력 저장 거부({name}): {message}')
        try:
            self._connection.commit()
        except sqlite3.Error as error:
            self.get_logger().error(f'이력 커밋 실패: {error}')


def main() -> None:
    """ROS 이력 기록 노드를 실행한다."""
    rclpy.init()
    try:
        node = HistoryWriteNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.get_logger().debug('이력 기록 노드를 종료합니다.')
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
