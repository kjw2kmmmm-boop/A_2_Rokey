"""
시험 전용 보조 노드 (저장소에 넣지 않음). mock 이 채우지 못하는 4개 인터페이스를 synthetic 으로 채운다.

  /facility/operation_isaac (FacilityOperation) → /facility/operation (mock_world) 로 그대로 전달
  /amr_control/open_valve (CloseValve)           → OPEN_SEC 뒤 성공 (synthetic)
  navigate_to_pose (NavigateToPose)              → NAV_SEC 뒤 성공 (synthetic)
  /lift/robot_pose (PoseStamped)                 → /demo_sequence/status 의 끝난 지게차 단계로 정한 좌표 (synthetic)
"""
import json
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from solvent_interfaces.action import CloseValve, FacilityOperation

OPEN_SEC = 3.0
NAV_SEC = 3.0
# 끝난 지게차 단계 → 그 뒤 지게차 위치 (map m). A (10.4, 6.0), B (10.4, 1.0), 초기 (6.5, 3.5)
POSE_AFTER = [
    ('L19_drive_initial', (6.5, 3.5)),
    ('L18_withdraw_B', (8.5, 1.5)),       # B 에서 1.9 m: 아직 이탈 아님
    ('L15_drive_B', (10.4, 1.0)),
    ('L10_drive_N2', (4.8, 6.0)),
    ('L08_withdraw_A', (8.5, 5.5)),       # A 에서 1.97 m: 아직 이탈 아님 → 다음 단계 뒤 이탈
    ('L05_drive_A', (10.4, 6.0)),
]
START = (6.5, 3.5)


class Shims(Node):
    def __init__(self) -> None:
        super().__init__('mock_shims')
        g = ReentrantCallbackGroup()
        self.inner = ActionClient(self, FacilityOperation, '/facility/operation', callback_group=g)
        ActionServer(self, FacilityOperation, '/facility/operation_isaac', self._facility, callback_group=g)
        ActionServer(self, CloseValve, '/amr_control/open_valve', self._open, callback_group=g)
        ActionServer(self, NavigateToPose, 'navigate_to_pose', self._nav, callback_group=g)
        self.pose_pub = self.create_publisher(PoseStamped, '/lift/robot_pose', 10)
        self.create_subscription(String, '/demo_sequence/status', self._status, 10, callback_group=g)
        self.done: set = set()
        self.create_timer(0.2, self._pose, callback_group=g)

    def _facility(self, handle):
        if not self.inner.wait_for_server(timeout_sec=5.0):
            handle.abort()
            return FacilityOperation.Result(success=False, failure_code='NO_SERVER')
        ev = threading.Event()
        box = {}
        fut = self.inner.send_goal_async(handle.request)
        fut.add_done_callback(lambda f: (box.update(gh=f.result()), ev.set()))
        ev.wait(30.0)
        gh = box.get('gh')
        if gh is None or not gh.accepted:
            handle.abort()
            return FacilityOperation.Result(success=False, failure_code='REJECTED')
        ev2 = threading.Event()
        rf = gh.get_result_async()
        rf.add_done_callback(lambda f: (box.update(r=f.result()), ev2.set()))
        ev2.wait(600.0)
        res = box.get('r')
        if res is None:
            handle.abort()
            return FacilityOperation.Result(success=False, failure_code='TIMEOUT')
        (handle.succeed if res.result.success else handle.abort)()
        return res.result

    def _open(self, handle):
        time.sleep(OPEN_SEC)
        handle.succeed()
        r = CloseValve.Result()
        r.success = True
        return r

    def _nav(self, handle):
        time.sleep(NAV_SEC)
        handle.succeed()
        return NavigateToPose.Result()

    def _status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.done = {k for k, v in d.get('step_states', {}).items() if v == 'DONE'}

    def _pose(self) -> None:
        xy = START
        for step, p in POSE_AFTER:
            if step in self.done:
                xy = p
                break
        m = PoseStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = xy
        m.pose.orientation.w = 1.0
        self.pose_pub.publish(m)


def main() -> None:
    rclpy.init()
    node = Shims()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
