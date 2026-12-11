"""Optional LaserScan metadata adapter; never changes range samples.

Subscribes to input_topic and publishes output_topic (sensor_msgs/LaserScan).
Parameters: input_topic, output_topic, standard use_sim_time. No services/actions.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from .scan_geometry import corrected_angle_max


class ScanAdapter(Node):
    """Validate and relay one LaserScan stream."""

    def __init__(self) -> None:
        super().__init__('ridgeback_scan_adapter')
        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_corrected')
        source = self.get_parameter('input_topic').value
        target = self.get_parameter('output_topic').value
        if not source.startswith('/') or not target.startswith('/') or source == target:
            raise ValueError('Distinct absolute scan topics required')
        self.publisher = self.create_publisher(LaserScan, target, QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.subscription = self.create_subscription(
            LaserScan, source, self.on_scan, qos_profile_sensor_data)
        self.reported = False
        self.get_logger().info(f'Scan adapter: {source} -> {target}')

    def on_scan(self, msg: LaserScan) -> None:
        """Reject invalid geometry or publish with corrected angle_max (rad)."""
        try:
            if len(msg.intensities) not in (0, len(msg.ranges)):
                raise ValueError('Intensity count mismatch')
            maximum = corrected_angle_max(msg.angle_min, msg.angle_max,
                                          msg.angle_increment, len(msg.ranges))
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        if maximum != msg.angle_max:
            if not self.reported:
                self.get_logger().info(f'Corrected angle_max: {msg.angle_max:.9f} -> '
                                       f'{maximum:.9f}, ranges={len(msg.ranges)}')
                self.reported = True
            msg.angle_max = maximum
        self.publisher.publish(msg)


def main(args=None) -> None:
    """Run the optional non-actuating adapter."""
    rclpy.init(args=args)
    node = None
    try:
        node = ScanAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
