#!/usr/bin/env python3
"""ROS 2 Jazzy mission; run in GPU PC ROS terminal, not Isaac Script Editor."""
import argparse
import math
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class AttemptFailed(RuntimeError):
    """A bounded motion attempt failed; no unconfirmed goal may remain."""


class Mission(Node):
    def __init__(self, args):
        super().__init__('ridgeback_six_point_patrol', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args = args
        self.buf = Buffer(node=self)
        self.listener = TransformListener(self.buf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.spin = ActionClient(self, Spin, '/spin')
        self.odom = None
        self.odom_wall = 0.0
        self.goal_handle = None
        self.goal_future = None
        self.create_subscription(Odometry, getattr(args, 'odom_topic', '/odom'), self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        self.odom = msg
        self.odom_wall = time.monotonic()

    def wait(self, predicate, timeout, label):
        end = time.monotonic()+timeout
        while rclpy.ok() and time.monotonic()<end:
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f'Timeout: {label}')

    def pose(self):
        t = self.buf.lookup_transform(getattr(self.args, 'map_frame', 'map'), getattr(self.args, 'base_frame', 'base_link'), Time()).transform
        return t.translation.x, t.translation.y, yaw(t.rotation)

    def tf_ready(self):
        try:
            self.pose()
            return True
        except TransformException:
            return False

    def ready(self):
        for name in (('navigation',) if getattr(self.args, 'mode', 'navigation') == 'slam' else ('localization', 'navigation')):
            service = f'/lifecycle_manager_{name}/is_active'
            for attempt in range(5):
                client = self.create_client(Trigger, service)
                try:
                    if not client.wait_for_service(timeout_sec=5):
                        continue
                    future = client.call_async(Trigger.Request())
                    self.wait(future.done, 8, service)
                    if future.result().success:
                        break
                except RuntimeError:
                    pass
                finally:
                    self.destroy_client(client)
            else:
                raise RuntimeError(f'Manager not confirmed active: {name}')
        for client in (self.nav,self.spin):
            if not client.wait_for_server(timeout_sec=10):
                raise RuntimeError('Required Nav2 action unavailable')
        self.wait(self.tf_ready,15,'map -> base_link')
        self.wait(lambda: self.odom is not None and time.monotonic()-self.odom_wall<1.0 and self.get_clock().now().nanoseconds>0,15,'odom/clock')

    def action(self, client, goal, label):
        self.get_logger().info(label)
        recoveries = 0

        def feedback(msg):
            nonlocal recoveries
            recoveries = max(recoveries, int(msg.feedback.number_of_recoveries))

        kwargs = {'feedback_callback': feedback} if client is self.nav else {}
        f = client.send_goal_async(goal, **kwargs)
        self.goal_future = f
        # A missing acceptance response is NOT a waypoint failure: the goal
        # might still be executing. Abort the mission instead of sending another.
        self.wait(f.done, 15, 'goal acceptance')
        self.goal_handle = f.result()
        self.goal_future = None
        if not self.goal_handle.accepted:
            self.goal_handle = None
            raise RuntimeError(f'Goal rejected: {label}')
        result = self.goal_handle.get_result_async()
        deadline = time.monotonic() + self.args.timeout
        reason = None
        while rclpy.ok() and not result.done():
            if client is self.nav and recoveries >= self.args.max_recoveries:
                reason = f'Nav2 recovery limit reached ({recoveries})'
                break
            if time.monotonic() >= deadline:
                reason = f'action timeout ({self.args.timeout:g}s wall time)'
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        if not rclpy.ok():
            raise RuntimeError('ROS context stopped during action')
        if reason is not None and not result.done():
            self.get_logger().warn(f'{label}: {reason}; cancelling')
            self.cancel_confirmed(result)
            self.settle()
            raise AttemptFailed(f'{label}: {reason}')
        status = result.result().status
        self.goal_handle = None
        if status == GoalStatus.STATUS_ABORTED:
            self.settle()
            raise AttemptFailed(f'{label}: Nav2 aborted')
        if status != GoalStatus.STATUS_SUCCEEDED:
            # Unexpected/external cancellation is not permission to move again.
            raise RuntimeError(f'{label}: unexpected terminal status={status}')

    def cancel_confirmed(self, result=None):
        """Do not permit another goal until the previous one is terminal."""
        if self.goal_future is not None:
            self.wait(self.goal_future.done, 5, 'pending goal acceptance')
            self.goal_handle = self.goal_future.result()
            self.goal_future = None
        if self.goal_handle is None or not self.goal_handle.accepted:
            self.goal_handle = None
            return
        if result is None:
            result = self.goal_handle.get_result_async()
        if not result.done():
            f = self.goal_handle.cancel_goal_async()
            self.wait(lambda: f.done() or result.done(), 5, 'cancel response')
            if f.done():
                f.result()  # propagate transport errors
        self.wait(result.done, 10, 'goal termination')
        status = result.result().status
        if status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
                          GoalStatus.STATUS_SUCCEEDED):
            raise RuntimeError(f'Goal termination not confirmed: status={status}')
        self.goal_handle = None
        print('Goal terminal status:', status, flush=True)

    def cancel(self):
        if not rclpy.ok():
            return
        try:
            self.cancel_confirmed()
        except Exception as exc:
            print(f'Cancellation not confirmed: {exc}. Pause simulation and verify robot stopped.', flush=True)

    def rotate(self, target, strict=True, retry=True):
        error=wrap(target-self.pose()[2])
        if abs(error)>math.radians(3):
            goal=Spin.Goal()
            goal.target_yaw=float(error)
            goal.time_allowance.sec=getattr(self.args, "spin_timeout", 30)
            self.action(self.spin,goal,f'Spin {math.degrees(error):.1f} deg')
        self.settle()
        error = wrap(target-self.pose()[2])
        self.get_logger().info(f'Heading error after settling: {math.degrees(error):.2f} deg')
        if strict and abs(error)>math.radians(20):
            self.get_logger().warn(f'Travel heading error={math.degrees(error):.2f} deg; Nav2 will align during travel.')
            if retry:
                self.rotate(target, strict=True, retry=False)

    def navigate(self,x,y,heading):
        p=PoseStamped()
        p.header.frame_id=getattr(self.args, 'map_frame', 'map')
        p.header.stamp=self.get_clock().now().to_msg()
        p.pose.position.x=float(x); p.pose.position.y=float(y)
        p.pose.orientation.z=math.sin(heading/2); p.pose.orientation.w=math.cos(heading/2)
        goal=NavigateToPose.Goal(); goal.pose=p
        self.action(self.nav,goal,f'Navigate ({x:.2f}, {y:.2f})')

    def check_final(self, name, x, y, target):
        cx, cy, heading = self.pose()
        distance = math.hypot(cx-x, cy-y)
        angle = abs(math.degrees(wrap(heading-target)))
        self.get_logger().info(
            f'{name}: target=({x:.3f}, {y:.3f}, {math.degrees(target):.1f} deg), '
            f'actual=({cx:.3f}, {cy:.3f}, {math.degrees(heading):.1f} deg), '
            f'position error={distance:.3f} m, yaw error={angle:.2f} deg')
        return distance <= 0.35 and angle <= 15.0

    def stopped(self):
        if self.odom is None or time.monotonic()-self.odom_wall>1.0:
            return False
        v=self.odom.twist.twist
        return math.hypot(v.linear.x,v.linear.y)<0.025 and abs(v.angular.z)<0.04

    def settle(self):
        start=None
        def settled():
            nonlocal start
            if not self.stopped():
                start=None; return False
            if start is None: start=time.monotonic()
            return time.monotonic()-start>=2.0
        self.wait(settled,15,'stationary robot')

