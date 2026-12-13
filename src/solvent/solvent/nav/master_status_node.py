"""
master_status_node: 마스터 로봇(AMR + 팔)이 멈췄는지, 어디 있는지를 매니저와 화면에 알린다. 로봇을 움직이지 않는다.

구독
  /odom (nav_msgs/Odometry): AMR 실제 속도
  /m0609/joint_states (sensor_msgs/JointState): 팔 관절. 위치 변화로 움직임을 판단한다
  /task_manager/safety_status (SafetyStatus): 화면에 보여 줄 작업 이름
  TF map → base_link: 위치
발행
  /master/status (RobotStatus): 정지/이동. 매니저가 안전 판단에 쓴다
  /master/robot_pose (PoseStamped, map), /master/robot_state (std_msgs/String JSON):
      프론트엔드, CCTV 로봇 가리기
파라미터: config/master_status.yaml

안전
  - odom 이 끊기면 /master/status 를 보내지 않는다 → 매니저가 관측 단절로 보고 정지한다
  - 팔 관절값이 끊기면 '멈춤'이 아니라 '모름'으로 보낸다
"""
import math
import time
from typing import Optional

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from solvent.common.constants import (
    ARM_JOINT_STATES_TOPIC, BASE_FRAME, MAP_FRAME, ROBOT_IDS, ROBOT_POSE_TOPIC_FORMAT,
    ROBOT_STATE_TOPIC_FORMAT,
)
from solvent.common.node_runner import run_node
from solvent.common.payloads import robot_state
from solvent.common.ros_msgs import require_positive, to_json_string
from solvent.common.watchdog import FreshnessWatch
from solvent.task_manager.ros_names import MASTER_STATUS_TOPIC, SAFETY_STATUS_TOPIC
from solvent_interfaces.msg import RobotStatus, SafetyStatus
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

ROBOT_ID = ROBOT_IDS[0]
PHASE_TASKS = {'ISOLATING': '공급 차단 대기', 'INSPECT_SOURCE': '누출 확인', 'AWAIT_TOOL': '청소 준비',
               'CLEANING': '누출 청소', 'DONE': '복구 승인 대기'}
MOTION_NAMES = {RobotStatus.MOTION_STOPPED: 'STOPPED', RobotStatus.MOTION_MOVING: 'MOVING',
                RobotStatus.MOTION_UNKNOWN: 'UNKNOWN'}


class JointMotion:
    """관절 위치가 일정 시간 동안 얼마나 변했는지로 팔 움직임을 판단한다 (속도 값을 안 주는 경우가 있어서)."""

    def __init__(self, moving_rad_s: float, window_sec: float) -> None:
        """moving_rad_s: 이보다 빠르면 움직이는 중, window_sec: 비교하는 시간 간격 (s)."""
        self._moving_rad_s = moving_rad_s
        self._window_sec = window_sec
        self._reference: Optional[tuple] = None
        self.moving: Optional[bool] = None       # 아직 모르면 None

    def update(self, now_sec: float, names, positions) -> None:
        """관절 위치 한 묶음 (rad)."""
        current = dict(zip(names, positions))
        if self._reference is None or now_sec < self._reference[0]:
            self._reference = (now_sec, current)
            return
        elapsed = now_sec - self._reference[0]
        if elapsed < self._window_sec:
            return
        before = self._reference[1]
        change = max((abs(value - before.get(name, value)) for name, value in current.items()),
                     default=0.0)
        self.moving = change / elapsed > self._moving_rad_s
        self._reference = (now_sec, current)


class MasterStatusNode(Node):
    """마스터 로봇 상태 발행."""

    def __init__(self) -> None:
        """값이 잘못되면 ValueError (시작하지 않음)."""
        super().__init__('master_status')
        self.linear_mps = self._positive('moving_linear_mps', 0.025)
        self.angular_rad_s = self._positive('moving_angular_rad_s', 0.04)
        timeout = self._positive('sensor_timeout_sec', 1.0)
        self.arm = JointMotion(self._positive('moving_joint_rad_s', 0.03),
                               self._positive('joint_window_sec', 0.3))
        self.odom_watch, self.arm_watch = FreshnessWatch(timeout), FreshnessWatch(timeout)
        self.base_moving = False
        self.task = '대기'
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(JointState, ARM_JOINT_STATES_TOPIC, self._on_joints,
                                 qos_profile_sensor_data)
        self.create_subscription(SafetyStatus, SAFETY_STATUS_TOPIC, self._on_safety, 10)
        self.status_pub = self.create_publisher(RobotStatus, MASTER_STATUS_TOPIC, 10)
        self.pose_pub = self.create_publisher(
            PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id=ROBOT_ID), 10)
        self.state_pub = self.create_publisher(
            String, ROBOT_STATE_TOPIC_FORMAT.format(robot_id=ROBOT_ID), 10)
        self.create_timer(self._positive('publish_period_sec', 0.2), self._publish)

    def _positive(self, name: str, default: float) -> float:
        return require_positive(name, self.declare_parameter(name, default).value)

    def _on_odom(self, msg: Odometry) -> None:
        twist = msg.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(map(math.isfinite, values)):
            return
        self.base_moving = (math.hypot(*values[:2]) > self.linear_mps
                            or abs(values[2]) > self.angular_rad_s)
        self.odom_watch.mark(time.monotonic())

    def _on_joints(self, msg: JointState) -> None:
        self.arm_watch.mark(time.monotonic())
        self.arm.update(time.monotonic(), msg.name, msg.position)

    def _on_safety(self, msg: SafetyStatus) -> None:
        self.task = PHASE_TASKS.get(msg.leak_phase, '대기') if msg.incident_id else '대기'

    def _motion(self) -> int:
        arm_known = self.arm_watch.is_fresh(time.monotonic()) and self.arm.moving is not None
        if self.base_moving or (arm_known and self.arm.moving):
            return RobotStatus.MOTION_MOVING
        return RobotStatus.MOTION_STOPPED if arm_known else RobotStatus.MOTION_UNKNOWN

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        if self.odom_watch.is_fresh(time.monotonic()):
            motion = self._motion()
            status = RobotStatus(robot_id=ROBOT_ID, motion=motion)
            status.header.stamp = stamp
            self.status_pub.publish(status)
            self.state_pub.publish(to_json_string(robot_state(MOTION_NAMES[motion], self.task)))
        else:
            self.get_logger().warn('/odom 이 오지 않아 로봇 상태를 보내지 않음 (매니저가 정지할 수 있음)',
                                   throttle_duration_sec=5.0)
        try:
            tf = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except TransformException as error:
            self.get_logger().warn(f'로봇 위치(TF) 없음: {error}', throttle_duration_sec=5.0)
            return
        pose = PoseStamped(header=tf.header)
        pose.pose.position.x = tf.transform.translation.x
        pose.pose.position.y = tf.transform.translation.y
        pose.pose.orientation = tf.transform.rotation
        self.pose_pub.publish(pose)


def main(args=None) -> int:
    """노드를 실행한다."""
    return run_node(MasterStatusNode, args=args)


if __name__ == '__main__':
    raise SystemExit(main())
