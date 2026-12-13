
import math
import time

import rclpy

from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


JOINT_NAMES = [
    "dummy_base_prismatic_x_joint",
    "dummy_base_prismatic_y_joint",
    "dummy_base_revolute_z_joint",
]

MAX_LINEAR_SPEED = 0.3
MAX_ANGULAR_SPEED = 0.5

CMD_TIMEOUT = 0.5
ODOM_TIMEOUT = 0.5


class RidgebackDrive(Node):

    def __init__(self):

        super().__init__("ridgeback_drive")

        self.joint_names = self.declare_parameter('joint_names', JOINT_NAMES).value
        self.max_linear_speed = self.declare_parameter('max_linear_speed', MAX_LINEAR_SPEED).value
        self.max_angular_speed = self.declare_parameter('max_angular_speed', MAX_ANGULAR_SPEED).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', CMD_TIMEOUT).value
        self.odom_timeout = self.declare_parameter('odom_timeout', ODOM_TIMEOUT).value
        if len(self.joint_names) != 3 or len(set(self.joint_names)) != 3 or not all(self.joint_names):
            raise ValueError('Expected three distinct X/Y/yaw joint names')
        if not all(math.isfinite(v) and v > 0 for v in (self.max_linear_speed, self.max_angular_speed, self.cmd_timeout, self.odom_timeout)):
            raise ValueError('Invalid drive limits/timeouts')
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self.yaw = 0.0

        self.last_cmd = None
        self.last_odom = None

        self.publisher = self.create_publisher(
            JointState,
            "/ridgeback/joint_command",
            10
        )

        self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_callback,
            10
        )

        self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.05,
            self.control
        )

        self.get_logger().info(
            "Ridgeback drive started."
        )

    def cmd_callback(self, msg):

        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z

        self.last_cmd = time.monotonic()

    def odom_callback(self, msg):

        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        self.last_odom = time.monotonic()

    def publish_velocity(self, vx, vy, wz):

        msg = JointState()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.name = self.joint_names

        msg.velocity = [
            float(vx),
            float(vy),
            float(wz)
        ]

        self.publisher.publish(msg)

    def control(self):

        now = time.monotonic()

        # Stop until command and odometry are available
        if self.last_cmd is None or self.last_odom is None:
            self.publish_velocity(0.0, 0.0, 0.0)
            return

        # Stop on communication timeout
        if (
            now - self.last_cmd > self.cmd_timeout
            or now - self.last_odom > self.odom_timeout
        ):
            self.publish_velocity(0.0, 0.0, 0.0)
            return

        vx = self.vx
        vy = self.vy
        wz = self.wz

        if not all(map(math.isfinite, [vx, vy, wz, self.yaw])):
            self.publish_velocity(0.0, 0.0, 0.0)
            return

        # Limit linear speed
        speed = math.hypot(vx, vy)

        if speed > self.max_linear_speed:

            ratio = self.max_linear_speed / speed

            vx *= ratio
            vy *= ratio

        # Limit angular speed
        wz = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, wz)
        )

        # Robot frame -> fixed joint frame
        world_vx = (
            vx * math.cos(self.yaw)
            - vy * math.sin(self.yaw)
        )

        world_vy = (
            vx * math.sin(self.yaw)
            + vy * math.cos(self.yaw)
        )

        self.publish_velocity(
            world_vx,
            world_vy,
            wz
        )


def main():

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    node = RidgebackDrive()

    try:

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():
            node.publish_velocity(0.0, 0.0, 0.0)
            time.sleep(0.1)

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
