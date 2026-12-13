"""기존 SQLite DB를 읽어 /db/get_history 응답을 제공한다."""

from contextlib import closing
from pathlib import Path
import sqlite3

import rclpy
from rclpy.node import Node
from solvent.history.history_store import handle_history_request, HistoryStore
from solvent_interfaces.msg import HistoryRecord
from solvent_interfaces.srv import GetHistory


class HistoryQueryNode(Node):
    """db_path 파라미터가 가리키는 기존 DB를 읽기 전용으로 조회한다."""

    def __init__(self) -> None:
        super().__init__('history_query')
        self.declare_parameter('db_path', '')
        self.create_service(GetHistory, '/db/get_history', self._query)

    def _query(self, request: GetHistory.Request,
               response: GetHistory.Response) -> GetHistory.Response:
        db_path = self.get_parameter('db_path').value
        if not db_path:
            response.message = 'db_path에 기존 SQLite DB 경로를 지정해 주세요.'
            return response
        try:
            with closing(sqlite3.connect(Path(db_path).resolve().as_uri() + '?mode=ro',
                                         uri=True)) as connection:
                result = handle_history_request(HistoryStore(connection), {
                    'from': request.from_time, 'to': request.to,
                    'zone': request.zone, 'type': request.type,
                })
        except sqlite3.Error as error:
            self.get_logger().error(f'이력 DB 열기 실패: {error}')
            response.message = '이력 DB를 열지 못했습니다.'
            return response
        response.success = result['success']
        response.message = result['message']
        response.records = [HistoryRecord(**row) for row in result['records']]
        return response


def main() -> None:
    """ROS 이력 조회 노드를 실행한다."""
    rclpy.init()
    try:
        node = HistoryQueryNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.get_logger().debug('이력 조회 노드를 종료합니다.')
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
