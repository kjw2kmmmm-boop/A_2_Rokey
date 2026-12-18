"""
지게차 가상 장애물 노드. 마스터 Nav2 costmap 에 지게차 몸통+포크 사각형을 넣는다.

왜: 마스터 2D 라이다가 낮은 포크와 지게차 뒤쪽을 제대로 못 봐서, 대기 위치의 지게차에 두 번 부딪혔다
(2026-12-18 Isaac). Nav2 설정 원본은 고치지 않고, leak_response_isaac.launch 가 만드는 임시 Nav2 설정에
이 점구름을 관측 소스(marking 만)로 더한다.

구독: /lift/robot_pose (PoseStamped, 몸통 원점·몸통 yaw), /lift/status (RobotStatus)
발행: /forklift_obstacle_cloud (PointCloud2, pose 와 같은 프레임, 점 높이 cloud_z_m)
호출: costmap 전체 비우기 서비스 (nav2_msgs/ClearEntireCostmap). 지게차가 멈추는 순간과
      움직이는 동안 clear_while_moving_period_sec 마다 부른다. marking 만 하는 소스라 지나온 자리가
      남기 때문이다. 비운 뒤 라이다와 이 점구름이 바로 다시 채운다.
파라미터 (config/forklift_obstacle.yaml): 크기·여유·점 간격(m), 발행 주기·자리 유효 시간(s), 서비스 이름.
자리가 pose_timeout_sec 넘게 안 오면 마지막 자리를 계속 낸다 (안 보이는 쪽보다 막힌 쪽이 안전).
"""
import struct

from geometry_msgs.msg import PoseStamped
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from solvent_interfaces.msg import RobotStatus

from ..common.constants import ROBOT_POSE_TOPIC_FORMAT
from ..common.geometry import quaternion_to_yaw
from ..common.node_runner import run_node
from ..common.ros_msgs import require_positive
from ..task_manager.ros_names import LIFT_STATUS_TOPIC
from .forklift_outline import outline_points

CLOUD_TOPIC = '/forklift_obstacle_cloud'


class ForkliftObstacleNode(Node):
    """지게차 윤곽을 점구름으로 계속 내고, 지게차가 지나간 자리는 costmap 비우기로 지운다."""

    def __init__(self) -> None:
        super().__init__('forklift_obstacle')
        p = self.declare_parameter
        self._front_m = require_positive('front_m', p('front_m', 1.72).value)
        self._rear_m = require_positive('rear_m', p('rear_m', 0.71).value)
        self._half_width_m = require_positive('half_width_m', p('half_width_m', 0.46).value)
        self._margin_m = float(p('margin_m', 0.15).value)
        if not 0.0 <= self._margin_m <= 1.0:
            raise ValueError(f'margin_m 은 0~1 m 여야 합니다: {self._margin_m}')
        self._spacing_m = require_positive('spacing_m', p('spacing_m', 0.05).value)
        self._z_m = require_positive('cloud_z_m', p('cloud_z_m', 0.3).value)
        self._pose_timeout_sec = require_positive('pose_timeout_sec',
                                                  p('pose_timeout_sec', 2.0).value)
        self._clear_period_sec = require_positive(
            'clear_while_moving_period_sec', p('clear_while_moving_period_sec', 3.0).value)
        period = require_positive('publish_period_sec', p('publish_period_sec', 0.2).value)
        services = list(p('clear_services', ['/local_costmap/clear_entirely_local_costmap',
                                             '/global_costmap/clear_entirely_global_costmap']).value)
        self._clients = [self.create_client(ClearEntireCostmap, name) for name in services]
        self._pub = self.create_publisher(PointCloud2, CLOUD_TOPIC, 10)
        self.create_subscription(PoseStamped, ROBOT_POSE_TOPIC_FORMAT.format(robot_id='lift'),
                                 self._on_pose, 10)
        self.create_subscription(RobotStatus, LIFT_STATUS_TOPIC, self._on_status, 10)
        self._pose = None
        self._pose_sec = None
        self._moving = None
        self._last_clear_sec = None
        self.create_timer(period, self._tick)
        self.get_logger().info(
            f'지게차 가상 장애물: 앞 {self._front_m} m, 뒤 {self._rear_m} m, 반폭 {self._half_width_m} m, '
            f'여유 {self._margin_m} m → {CLOUD_TOPIC}')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_pose(self, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        self._pose = (msg.header.frame_id or 'map', msg.pose.position.x, msg.pose.position.y,
                      quaternion_to_yaw(q.x, q.y, q.z, q.w))
        self._pose_sec = self._now_sec()

    def _on_status(self, msg: RobotStatus) -> None:
        moving = msg.motion == RobotStatus.MOTION_MOVING
        stopped = msg.motion == RobotStatus.MOTION_STOPPED
        if not (moving or stopped):
            return
        if self._moving and stopped:
            self.get_logger().info('[robot=lift] 지게차 정지: costmap 을 비워 지나온 자리를 지운다')
            self._clear()
        self._moving = moving

    def _tick(self) -> None:
        now = self._now_sec()
        if self._pose is None:
            self.get_logger().warning('[robot=lift] 지게차 자리를 아직 못 받음', throttle_duration_sec=10.0)
            return
        if now - self._pose_sec > self._pose_timeout_sec:
            self.get_logger().warning('[robot=lift] 지게차 자리 끊김: 마지막 자리를 계속 장애물로 낸다',
                                      throttle_duration_sec=10.0)
        if self._moving and (self._last_clear_sec is None
                             or now - self._last_clear_sec >= self._clear_period_sec):
            self._clear()
        frame, x, y, yaw = self._pose
        points = outline_points(x, y, yaw, front_m=self._front_m, rear_m=self._rear_m,
                                half_width_m=self._half_width_m, margin_m=self._margin_m,
                                spacing_m=self._spacing_m)
        self._pub.publish(self._cloud(frame, points))

    def _clear(self) -> None:
        self._last_clear_sec = self._now_sec()
        for client in self._clients:
            if not client.service_is_ready():
                self.get_logger().warning(f'{client.srv_name} 없음: costmap 비우기 건너뜀',
                                          throttle_duration_sec=10.0)
                continue
            client.call_async(ClearEntireCostmap.Request())   # 결과는 기다리지 않는다 (콜백 블로킹 금지)

    def _cloud(self, frame: str, points: list) -> PointCloud2:
        msg = PointCloud2()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width = 1, len(points)
        msg.fields = [PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
                      for index, name in enumerate('xyz')]
        msg.is_bigendian, msg.point_step, msg.is_dense = False, 12, True
        msg.row_step = 12 * len(points)
        msg.data = b''.join(struct.pack('<fff', px, py, self._z_m) for px, py in points)
        return msg


def main(args=None) -> None:
    """노드 실행. 아무것도 움직이지 않는 노드라 정지 처리는 없다."""
    run_node(ForkliftObstacleNode, args=args)
