"""
mock_master_node: Isaac 없이 누출 대응 흐름을 시험하는 가짜 마스터 로봇 (시험 전용). 실제 로봇과 같이 켜지 않는다.

네비·팔·비전·시뮬레이터 누출·CCTV 감지를 흉내 낸다. 매니저, leak_response, leak_scenario 는 진짜 노드를 쓴다.

액션 서버: /spill_approach/navigate, /arm_control/move_arm, /arm_control/clean_area,
    /amr_control/close_valve
서비스: /vision/verify_area
발행: /master/status, /master/robot_pose, /master/robot_state, TF map → base_link,
      /sim/leak_state, /leak_event (detected), /leak_detector/spill
구독: /sim/leak_command
파라미터
  speed_mps: 이동 속도, arm_sec: 팔 동작 한 번 시간, detect_delay_sec: 누출 발생 → CCTV 감지,
  residue_attempts: 이 회차까지는 청소해도 조금 남는다 (다시 청소 시험),
  nav_fail: 이동을 항상 실패시킨다 (실패 처리 시험), growing: 웅덩이가 계속 커진다 (누출 지속 시험)
"""
import math
import threading
import time
from typing import Callable

from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from solvent.common.constants import (
    BASE_FRAME, CLEAN_AREA_ACTION, CLOSE_VALVE_ACTION, LEAK_EVENT_TOPIC, MAP_FRAME,
    MOVE_ARM_ACTION, NAVIGATE_TO_SPILL_ACTION, ROBOT_IDS, ROBOT_POSE_TOPIC_FORMAT,
    ROBOT_STATE_TOPIC_FORMAT, SIM_LEAK_COMMAND_TOPIC, SIM_LEAK_STATE_TOPIC, SPILL_DETECTION_TOPIC,
    VERIFY_AREA_SERVICE,
)
from solvent.common.geometry import yaw_to_quaternion
from solvent.common.node_runner import run_node
from solvent.common.payloads import leak_event, LEAK_STAGE_DETECTED, robot_state
from solvent.common.ros_msgs import (
    make_pose_stamped, parse_json_string, require_positive, to_json_string,
)
from solvent.nav.spill_approach_plan import approach_radius, disk_from_regions
from solvent.task_manager.ros_names import MASTER_STATUS_TOPIC
from solvent_interfaces.action import CleanArea, CloseValve, MoveArm, NavigateToSpill
from solvent_interfaces.msg import RobotStatus, SpillDetection, SpillRegion
from solvent_interfaces.srv import VerifyArea
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

ROBOT_ID = ROBOT_IDS[0]
START_POSE = (1.0, 3.5, 0.0)
STEP_SEC = 0.05
RESIDUE_DIAMETER_M = 0.10
GROWTH_M_PER_SEC = 0.02
# spill_navigation.yaml 과 같은 값 (접근 정지 거리를 똑같이 계산하려고)
APPROACH_M, FOOTPRINT_M, MARGIN_M, TOLERANCE_M = 0.95, 0.68, 0.10, 0.04


class MockMasterNode(Node):
    """가짜 로봇 + 가짜 누출."""

    def __init__(self) -> None:
        """시험용 파라미터를 읽고 통신을 연다."""
        super().__init__('mock_master')
        declare = self.declare_parameter
        self.speed = require_positive('speed_mps', declare('speed_mps', 1.0).value)
        self.arm_sec = require_positive('arm_sec', declare('arm_sec', 0.5).value)
        self.detect_delay = require_positive('detect_delay_sec',
                                             declare('detect_delay_sec', 1.0).value)
        self.residue_attempts = int(declare('residue_attempts', 1).value)
        declare('nav_fail', False)         # 실행 중에 ros2 param set 으로 바꿀 수 있다
        declare('growing', False)
        self.lock = threading.Lock()
        self.pose, self.task, self.moving = START_POSE, '대기', False
        self.leak: dict = {}               # x, y, diameter_m, since, event_id, announced
        self.leak_count = 0
        group = ReentrantCallbackGroup()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.status_pub = self.create_publisher(RobotStatus, MASTER_STATUS_TOPIC, 10)
        self.pose_pub = self.create_publisher(
            PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id=ROBOT_ID), 10)
        self.state_pub = self.create_publisher(
            String, ROBOT_STATE_TOPIC_FORMAT.format(robot_id=ROBOT_ID), 10)
        self.sim_pub = self.create_publisher(String, SIM_LEAK_STATE_TOPIC, 10)
        self.event_pub = self.create_publisher(String, LEAK_EVENT_TOPIC, 10)
        self.spill_pub = self.create_publisher(SpillDetection, SPILL_DETECTION_TOPIC, 10)
        self.create_subscription(String, SIM_LEAK_COMMAND_TOPIC, self._on_command, 10,
                                 callback_group=group)
        self.create_service(VerifyArea, VERIFY_AREA_SERVICE, self._on_verify, callback_group=group)
        self.servers = [
            ActionServer(self, action, topic, execute, callback_group=group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)
            for action, topic, execute in (
                (NavigateToSpill, NAVIGATE_TO_SPILL_ACTION, self._navigate),
                (MoveArm, MOVE_ARM_ACTION, self._move_arm),
                (CleanArea, CLEAN_AREA_ACTION, self._clean),
                (CloseValve, CLOSE_VALVE_ACTION, self._close_valve))]
        self.create_timer(0.1, self._publish, callback_group=group)
        self.create_timer(0.5, self._publish_leak, callback_group=group)
        self.get_logger().warn('가짜 마스터 로봇 (시험 전용). 실제 로봇 노드와 같이 켜지 마세요')

    # ── 로봇 ─────────────────────────────────────────────
    def _run(self, goal_handle, result, task: str, work: Callable[[], str]):
        """동작 하나를 흉내 낸다. work 가 예외를 내면 실패, 취소 요청이면 취소로 끝낸다."""
        self.task, self.moving = task, True
        try:
            result.message = work()
            result.success = True
        except (RuntimeError, ValueError) as error:
            result.message = str(error)
        finally:
            self.task, self.moving = '대기', False
        self.get_logger().info(f'{task}: {result.message}')
        if result.success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    @staticmethod
    def _pause(goal_handle, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                raise RuntimeError('취소됨')
            time.sleep(STEP_SEC)

    def _fault(self, name: str) -> bool:
        """고장 시험 스위치(파라미터)가 켜져 있는지."""
        return bool(self.get_parameter(name).value)

    def _navigate(self, goal_handle) -> NavigateToSpill.Result:
        goal, result = goal_handle.request, NavigateToSpill.Result(distance_m=math.nan)

        def work() -> str:
            if self._fault('nav_fail'):
                raise RuntimeError('시험용 이동 실패')
            disk = disk_from_regions([(r.x_min_m, r.y_min_m, r.x_max_m, r.y_max_m)
                                      for r in goal.regions])
            stop = goal.distance_m if goal.mode == NavigateToSpill.Goal.MODE_ADJUST else \
                approach_radius(disk.radius, APPROACH_M, FOOTPRINT_M, MARGIN_M, TOLERANCE_M)
            side = 1.0 if disk.y > START_POSE[1] else -1.0       # 통로 쪽에서 다가간다
            target = (disk.x, disk.y - side * stop, side * math.pi / 2.0)
            start = self.pose
            steps = max(1, int(math.dist(start[:2], target[:2]) / self.speed / STEP_SEC))
            for i in range(1, steps + 1):
                self._pause(goal_handle, STEP_SEC)
                self.pose = (start[0] + (target[0] - start[0]) * i / steps,
                             start[1] + (target[1] - start[1]) * i / steps, target[2])
            result.distance_m = math.dist(self.pose[:2], (disk.x, disk.y))
            return f'누출 중심에서 {result.distance_m:.3f} m 앞에 정지'

        self._run(goal_handle, result, '이동', work)
        result.stopped = True
        return result

    def _move_arm(self, goal_handle) -> MoveArm.Result:
        result = MoveArm.Result(coverage=1.0)
        look = goal_handle.request.pose == MoveArm.Goal.POSE_LOOK_DOWN

        def work() -> str:
            self._pause(goal_handle, self.arm_sec)
            return '확인 자세 도착' if look else '접은 자세 도착'

        return self._run(goal_handle, result, '팔 자세', work)

    def _clean(self, goal_handle) -> CleanArea.Result:
        attempt = goal_handle.request.attempt

        def work() -> str:
            self._pause(goal_handle, self.arm_sec * 4)
            with self.lock:
                if attempt <= self.residue_attempts and self.leak:
                    self.leak['diameter_m'] = RESIDUE_DIAMETER_M
                else:
                    self.leak = {}
            return f'{attempt}회차 닦기 끝'

        return self._run(goal_handle, CleanArea.Result(coverage=1.0), '청소', work)

    def _close_valve(self, goal_handle) -> CloseValve.Result:
        valve_id = goal_handle.request.valve_id

        def work() -> str:
            self._pause(goal_handle, self.arm_sec * 4)
            return f'{valve_id} 잠김'

        return self._run(goal_handle, CloseValve.Result(valve_id=valve_id, valve_angle_rad=1.57),
                         '밸브 잠금', work)

    # ── 누출·비전 ────────────────────────────────────────
    def _region(self) -> SpillRegion:
        half = self.leak['diameter_m'] / 2.0
        x, y = self.leak['x'], self.leak['y']
        return SpillRegion(x_min_m=x - half, y_min_m=y - half, x_max_m=x + half, y_max_m=y + half)

    def _on_verify(self, request: VerifyArea.Request, response: VerifyArea.Response):
        response.success, response.coverage = True, 1.0
        response.header.frame_id = MAP_FRAME
        response.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            if self.leak:
                response.verdict = VerifyArea.Response.REMAIN
                response.remaining = [self._region()]
                response.residual_area_m2 = math.pi * self.leak['diameter_m'] ** 2 / 4.0
            else:
                response.verdict = VerifyArea.Response.CLEAN
        response.message = f'[incident={request.incident_id}] 가짜 확인'
        return response

    def _on_command(self, msg: String) -> None:
        data = parse_json_string(msg) or {}
        with self.lock:
            if data.get('action') == 'spawn':
                self.leak_count += 1
                self.leak = {'x': data['x'], 'y': data['y'], 'diameter_m': data['diameter_m'],
                             'since': time.monotonic(), 'announced': False,
                             'event_id': f'mock-{int(time.time())}-{self.leak_count}'}
            else:
                self.leak = {}
        self._publish_leak(reply_id=data.get('id'))

    def _publish_leak(self, reply_id=None) -> None:
        with self.lock:
            leak = self.leak
            if leak and self._fault('growing'):
                leak['diameter_m'] += GROWTH_M_PER_SEC * 0.5
            self.sim_pub.publish(to_json_string({
                'reply_id': reply_id, 'success': True, 'message': '', 'active': bool(leak),
                'leaking': self._fault('growing'), 'x': leak.get('x'), 'y': leak.get('y'),
                'diameter_m': leak.get('diameter_m')}))
            if not leak or time.monotonic() - leak['since'] < self.detect_delay:
                return
            spill = SpillDetection(event_id=leak['event_id'], camera_id='cctv1', zone='floor',
                                   regions=[self._region()])
            announce, leak['announced'] = not leak['announced'], True
        spill.header.frame_id = MAP_FRAME
        spill.header.stamp = self.get_clock().now().to_msg()
        self.spill_pub.publish(spill)
        if announce:
            self.event_pub.publish(to_json_string(leak_event(
                leak['event_id'], 'floor', LEAK_STAGE_DETECTED, 'cctv1', leak['x'], leak['y'])))

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = self.pose
        motion = RobotStatus.MOTION_MOVING if self.moving else RobotStatus.MOTION_STOPPED
        status = RobotStatus(robot_id=ROBOT_ID, motion=motion)
        status.header.stamp = stamp
        self.status_pub.publish(status)
        self.state_pub.publish(to_json_string(
            robot_state('MOVING' if self.moving else 'STOPPED', self.task)))
        self.pose_pub.publish(make_pose_stamped(x, y, yaw, MAP_FRAME, stamp))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, MAP_FRAME, BASE_FRAME
        tf.transform.translation.x, tf.transform.translation.y = x, y
        _, _, tf.transform.rotation.z, tf.transform.rotation.w = yaw_to_quaternion(yaw)
        self.tf_broadcaster.sendTransform(tf)


def main(args=None) -> int:
    """노드를 실행한다."""
    return run_node(MockMasterNode, args=args, executor=MultiThreadedExecutor)


if __name__ == '__main__':
    raise SystemExit(main())
