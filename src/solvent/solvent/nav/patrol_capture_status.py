"""Optional, read-only patrol progress telemetry for presentation capture.

This module does not issue navigation goals, modify tolerances or command motion.
The ROS reporter publishes full, latched JSON snapshots on /patrol_capture/status.
"""
import math
import uuid
import json

STATUS_TOPIC = '/patrol_capture/status'


class PatrolCaptureState:
    """Manage selected waypoint statuses (map metres, heading degrees)."""

    def __init__(self, points, frame='map'):
        self.mission_id = uuid.uuid4().hex
        self.frame = frame
        self.points = [
            dict(name=name, x_m=x, y_m=y, yaw_deg=yaw, status='pending',
                 attempt=0, reason='', position_error_m=None, yaw_error_deg=None)
            for name, x, y, yaw in points
        ]
        self.phase = 'waiting'
        self.active_index = None
        self.reason = ''

    def begin(self):
        """Indicate that mission readiness was confirmed."""
        self.phase = 'running'

    def attempt(self, index, number):
        """Mark the actual waypoint attempt, not inferred proximity."""
        self.active_index = index
        self.points[index].update(status='active', attempt=number, reason='')

    def retry(self, index, reason):
        """Record a retry without claiming that the target was reached."""
        self.points[index].update(status='retry', reason=str(reason))

    def reached(self, index, actual):
        """Called only after the existing final pose and settle checks pass."""
        p = self.points[index]
        x, y, yaw = actual
        delta = yaw - math.radians(p['yaw_deg'])
        p.update(status='reached', reason='',
                 position_error_m=math.hypot(x-p['x_m'], y-p['y_m']),
                 yaw_error_deg=abs(math.degrees(math.atan2(math.sin(delta), math.cos(delta)))))
        self.active_index = None

    def skipped(self, index, reason):
        """Record a terminal unsuccessful waypoint."""
        self.points[index].update(status='skipped', reason=str(reason))
        self.active_index = None

    def finish(self, phase, reason=''):
        """Publish the terminal mission outcome without inventing arrival."""
        self.phase = phase
        self.reason = str(reason)
        if phase in ('failed', 'interrupted') and self.active_index is not None:
            p = self.points[self.active_index]
            if p['status'] in ('active', 'retry'):
                p.update(status='aborted', reason=self.reason)
        self.active_index = None

    def snapshot(self):
        """Return a complete serializable state for late subscribers."""
        return dict(mission_id=self.mission_id, frame_id=self.frame,
                    phase=self.phase, active_index=self.active_index,
                    reason=self.reason, points=[dict(p) for p in self.points])


class CaptureReporter:
    """Publish observational status; telemetry failure does not alter motion."""

    def __init__(self, node, points, frame):
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        self.node = node
        self.message_type = String
        self.state = PatrolCaptureState(points, frame)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = node.create_publisher(String, STATUS_TOPIC, qos)

    def emit(self, event, *args):
        """Apply and publish a state update, without changing patrol flow."""
        try:
            getattr(self.state, event)(*args)
            payload = self.state.snapshot()
            payload['stamp_ns'] = self.node.get_clock().now().nanoseconds
            self.pub.publish(self.message_type(data=json.dumps(payload, ensure_ascii=False)))
        except Exception as exc:
            self.node.get_logger().warn(f'Capture telemetry update failed: {exc}')

    def flush(self):
        """Allow final reliable status to be acknowledged after motion ends."""
        try:
            from rclpy.duration import Duration
            if not self.pub.wait_for_all_acked(Duration(seconds=0.5)):
                self.node.get_logger().warn('Capture final delivery acknowledgement timed out')
        except Exception as exc:
            self.node.get_logger().warn(f'Capture final delivery not confirmed: {exc}')
