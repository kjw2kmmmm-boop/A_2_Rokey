"""Navigation-only operations using existing Nav2 actions, TF, scan and odometry.

No custom inter-node interface. Standalone CLI is preview-only unless enabled.
Parameters: see spill_navigation.yaml. No new publishers or action servers.
"""
import math
import time
from dataclasses import dataclass

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from . import spill_names as names
from .navigation_client import wrap, yaw
from .timing_policy import ClockMonitor, timestamp_valid, yaw_progress_ok
from .spill_boundary import boundary_candidates, boundary_rotation, boundary_translation, edge_reference
from .spill_geometry import (Disk, candidates, clear_segment, clear_spills, segment_distance,
                             rotation_adjustment, longitudinal_adjustment, parse_disks)


class ReadinessError(RuntimeError):
    """No motion issued because required observations/endpoints were unavailable."""


class NoSafeApproach(RuntimeError):
    """No safe candidate was found before issuing a motion goal."""


class InputRejected(RuntimeError):
    """Preflight rejected a request before issuing motion."""


class NoPath(RuntimeError):
    """Planner returned a confirmed unsuccessful result."""


@dataclass(frozen=True)
class MotionResult:
    """Local Python result, not a shared ROS message."""

    success: bool
    stopped: bool
    message: str
    actual_pose: tuple[float, float, float] | None = None


class SpillNavigationNode(Node):
    """Run one local Navigation operation at a time; latch uncertain stops."""

    def __init__(self) -> None:
        super().__init__('spill_navigation_node')
        defaults = dict(map_frame='map', base_frame='base_link', radius_m=.88, approach_radius_m=.95, approach_max_distance_m=1.0,
                        home_configured=False, home_pose=[0.,0.,0.],
                        max_reach_m=.9, footprint_radius_m=.68, spill_margin_m=.10,
                        samples=72, fine_speed_mps=.03, fine_clearance_buffer_m=.025, max_adjustment_m=.35,
                        max_rotation_rad=.785398, xy_tolerance_m=.04,
                        yaw_tolerance_rad=.087266, fine_tolerance_m=.02,
                        motion_timeout_sec=180., freshness_sec=1., grid_freshness_sec=3.,
                        stop_timeout_sec=15., settle_sec=2., max_recoveries=2,
                        scan_topic=names.SCAN, execute=False,
                        operation='approach', target_xy=[0., 0.],
                        target_configured=False, hazard_disks=[0., 0., 0.],
                        hazards_configured=False,
                        readiness_timeout_sec=15., fine_yaw_tolerance_rad=.0349066,
                        lateral_tolerance_m=.05, min_translation_m=.01,
                        stationary_linear_mps=.025, stationary_angular_radps=.04,
                        behavior_timeout_sec=30, spin_timeout_sec=60,
                        planner_id='GridBased', tf_future_tolerance_sec=1.,
                        sensor_future_tolerance_sec=.1, clock_stall_sec=1.,
                        yaw_max_attempts=3, yaw_min_progress_rad=.005,
                        odom_topic=names.ODOM, costmap_topic=names.COSTMAP)
        for key, val in defaults.items():
            setattr(self, key, self.declare_parameter(key, val).value)
        for key, val in defaults.items():
            if key in ('tf_future_tolerance_sec', 'sensor_future_tolerance_sec'):
                if not math.isfinite(getattr(self, key)) or not 0 <= getattr(self, key) <= 1.0:
                    raise ValueError(f'Invalid {key}')
                continue
            if type(val) in (float, int) and not (math.isfinite(getattr(self,key))
                                                       and getattr(self,key)>0):
                raise ValueError(f'Invalid {key}')
        if not 1 <= self.yaw_max_attempts <= 3:
            raise ValueError("yaw_max_attempts must be 1..3")
        if (self.approach_radius_m+self.xy_tolerance_m>self.approach_max_distance_m
                or self.approach_radius_m <= self.radius_m
                or self.radius_m+self.fine_tolerance_m>self.max_reach_m+1e-9
                or self.spill_margin_m<.1 or self.samples>360 or self.footprint_radius_m<.674
                or len(self.home_pose)!=3 or not all(map(math.isfinite,self.home_pose))
                or len(self.target_xy)!=2 or not all(map(math.isfinite,self.target_xy))
                or len(self.hazard_disks)%3 != 0
                or not all(map(math.isfinite,self.hazard_disks))):
            raise ValueError('Invalid reach, footprint or target configuration')
        # 접근(approach)에서 Nav2 가 마지막 몇 cm 를 못 좁혀 '진척 없음'으로 끝나도, 멈춤이 확인되고 목표에서
        # 이 거리(m) 안이면 도착으로 본다. 청소 거리는 다음 ADJUST 가 다시 맞춘다 (2026-12-18 Isaac: 7 cm 앞에서 50 s 정체).
        # 0 이면 끔 (예전처럼 실패).
        self.nav_near_accept_m = float(self.declare_parameter('nav_near_accept_m', 0.0).value)
        if not (math.isfinite(self.nav_near_accept_m) and 0.0 <= self.nav_near_accept_m <= 0.30):
            raise ValueError('nav_near_accept_m must be within 0..0.30 m')
        # 움직이다 실패해도 정지가 확인됐으면 실패를 잠그지 않아 다시 요청할 수 있다. false 면 예전처럼 잠근다.
        self.retry_after_stopped_failure = bool(
            self.declare_parameter('retry_after_stopped_failure', False).value)
        self.busy = False
        self.fault = False
        self.data = {}
        self.clock_monitor = ClockMonitor()
        self.motion_issued = False
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.home = tuple(self.home_pose) if self.home_configured else None
        self.disks = ()
        self.spill_bounds = None  # only the integrated rectangle-aware adapter sets this
        self.active = None
        self.pending = None
        self.tf_buffer = Buffer(node=self)
        self.listener = TransformListener(self.tf_buffer,self)
        for key, typ, topic in [('odom',Odometry,self.odom_topic),
                                ('scan',LaserScan,self.scan_topic),
                                ('grid',Costmap,self.costmap_topic)]:
            qos = (QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if key=='grid' else sensor_qos)
            self.create_subscription(typ,topic,lambda m,k=key:self.receive(k,m),qos)
        self.nav_clients = {k:ActionClient(self,t,n) for k,t,n in [
            ('nav',NavigateToPose,names.NAV),('plan',ComputePathToPose,names.PLAN),
            ('spin',Spin,names.SPIN),('forward',DriveOnHeading,names.FORWARD),
            ('back',BackUp,names.BACK)]}

    def check_clock(self) -> None:
        """Watch the existing ROS TimeSource using a monotonic timeout."""
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('use_sim_time must be true')
        problem = self.clock_monitor.observe(
            self.get_clock().now().nanoseconds, time.monotonic(),
            self.clock_stall_sec)
        if self.clock_monitor.reset_detected:
            self.fault = True
        if problem:
            raise RuntimeError(problem)

    def receive(self,key,msg):
        """Cache observation with monotonic reception time."""
        self.data[key]=(msg,time.monotonic())

    def fresh(self,key,limit=None):
        """Require both reception and ROS stamp freshness."""
        limit=self.freshness_sec if limit is None else limit
        pair=self.data.get(key)
        if pair is None or time.monotonic()-pair[1]>limit:
            raise RuntimeError(f'Stale {key}: no data' if pair is None else
                               f'Stale {key}: receive age={time.monotonic()-pair[1]:.2f}s, limit={limit:.2f}s')
        msg=pair[0]
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        now=self.get_clock().now().nanoseconds
        if not timestamp_valid(stamp, now, limit, self.sensor_future_tolerance_sec):
            raise RuntimeError(f'Invalid timestamp: {key}; now={now/1e9:.6f}, '
                               f'stamp={stamp/1e9:.6f}, age={(now-stamp)/1e9:.6f}s, '
                               f'allowed=[-{self.sensor_future_tolerance_sec}, {limit}]s')
        return msg

    def pose(self):
        """Read fresh map-to-base pose."""
        t=self.tf_buffer.lookup_transform(self.map_frame,self.base_frame,Time())
        age=(self.get_clock().now().nanoseconds-Time.from_msg(t.header.stamp).nanoseconds)/1e9
        p=t.transform
        result=(p.translation.x,p.translation.y,yaw(p.rotation))
        if (Time.from_msg(t.header.stamp).nanoseconds <= 0
                or not -self.tf_future_tolerance_sec <= age <= self.freshness_sec
                or not all(map(math.isfinite, result))):
            raise RuntimeError(f'Stale or invalid TF: age={age:.6f}s')
        return result

    def pose_msg(self,p):
        """Build a stamped planar pose."""
        m=PoseStamped()
        m.header.frame_id=self.map_frame
        m.header.stamp=self.get_clock().now().to_msg()
        m.pose.position.x,m.pose.position.y=p[:2]
        m.pose.orientation.z=math.sin(p[2]/2)
        m.pose.orientation.w=math.cos(p[2]/2)
        return m

    def interlock(self) -> None:
        """Check Navigation-owned observations and operation deadline."""
        if not rclpy.ok() or time.monotonic() >= self.operation_deadline:
            raise RuntimeError('Operation deadline or ROS shutdown')
        self.check_observations()

    def check_observations(self):
        self.check_clock()
        self.fresh('odom')
        scan = self.fresh('scan')
        if not scan.ranges or not any(
            math.isfinite(v) and scan.range_min <= v <= scan.range_max
            for v in scan.ranges
        ):
            raise RuntimeError('No valid scan')
        self.grid()
        self.pose()

    def readiness_problem(self):
        try:
            self.check_observations()
            missing = [key for key, client in self.nav_clients.items() if not client.server_is_ready()]
            return f'Action servers not ready: {missing}' if missing else None
        except Exception as exc:
            return str(exc) or type(exc).__name__

    def grid(self):
        """Return fresh global map in configured frame."""
        g=self.fresh('grid',self.grid_freshness_sec)
        if g.header.frame_id!=self.map_frame:
            raise RuntimeError('Costmap frame mismatch')
        return g

    def stopped(self):
        """Check observed speed, not merely action completion."""
        try:
            self.check_clock()
            v=self.fresh('odom').twist.twist
            return (math.hypot(v.linear.x,v.linear.y)<self.stationary_linear_mps
                    and abs(v.angular.z)<self.stationary_angular_radps)
        except RuntimeError:
            return False

    def settle(self, monitor: bool = True) -> bool:
        """Require distinct fresh stationary odometry samples over a time interval."""
        deadline = time.monotonic() + self.stop_timeout_sec
        start = None
        last_stamp = None
        last_sample_wall = None
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.05)
            if monitor:
                self.interlock()
            if not self.stopped():
                start = None
                last_stamp = None
                last_sample_wall = None
                continue
            stamp = Time.from_msg(self.fresh('odom').header.stamp).nanoseconds
            if stamp == last_stamp:
                continue
            sample_wall = time.monotonic()
            if (last_stamp is not None and (stamp < last_stamp
                    or sample_wall - last_sample_wall > self.freshness_sec)):
                start = None
            last_stamp = stamp
            last_sample_wall = sample_wall
            start = sample_wall if start is None else start
            if time.monotonic() - start >= self.settle_sec:
                return True
        return False

    def wait_future(self, future, deadline: float, monitor: bool = False):
        """Spin callbacks from the CLI thread, never from a subscription callback."""
        while not future.done():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise RuntimeError('Action deadline exceeded')
            rclpy.spin_once(self, timeout_sec=.03)
            if monitor:
                self.interlock()
        return future.result()

    def cancel_confirmed(self):
        """Resolve pending acceptance and confirm child terminal state."""
        deadline=time.monotonic()+self.stop_timeout_sec
        if self.pending is not None:
            self.active=self.wait_future(self.pending,deadline)
            self.pending=None
        if self.active is not None and self.active.accepted:
            result=self.active.get_result_async()
            if not result.done():
                self.wait_future(self.active.cancel_goal_async(),deadline)
            terminal=self.wait_future(result,deadline).status
            if terminal not in (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_ABORTED,
                                GoalStatus.STATUS_CANCELED):
                raise RuntimeError('Child termination unconfirmed')
        self.active=None

    def action(self, key, goal):
        """Execute child action; check health throughout acceptance and result."""
        self.interlock()
        self.get_logger().info(f'Nav2 action: {key}, goal={goal}')
        client=self.nav_clients[key]
        if not client.server_is_ready():
            raise RuntimeError(f'Unavailable action {key}')
        deadline=min(self.operation_deadline,time.monotonic()+self.motion_timeout_sec)
        recoveries=[0]
        def feedback(msg):
            recoveries[0]=max(recoveries[0],msg.feedback.number_of_recoveries)
        kwargs={'feedback_callback':feedback} if key=='nav' else {}
        if key != "plan":
            self.motion_issued = True
        self.pending=client.send_goal_async(goal,**kwargs)
        self.active=self.wait_future(self.pending,deadline,True)
        self.pending=None
        if not self.active.accepted:
            self.active=None
            raise RuntimeError(f'Rejected {key}')
        future=self.active.get_result_async()
        while not future.done():
            self.interlock()
            if recoveries[0]>=self.max_recoveries or time.monotonic()>=deadline:
                raise RuntimeError(f'{key} timeout or recovery limit')
            # During any motion, stop before entering conservative spill clearance.
            if key!='plan':
                p=self.pose()
                problem = self.clearance_problem(p,p)
                if problem:
                    raise RuntimeError('Current footprint clearance violated: ' + problem)
            rclpy.spin_once(self, timeout_sec=.03)
        result=future.result()
        if result.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                 GoalStatus.STATUS_CANCELED):
            raise RuntimeError(f'{key} terminal status unconfirmed: {result.status}')
        self.active=None
        if key=='plan' and result.status==GoalStatus.STATUS_ABORTED:
            raise NoPath('Planner aborted')
        if result.status!=GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{key} terminal status {result.status}')
        if getattr(result.result, 'error_code', 0) != 0:
            raise RuntimeError(f'{key} returned error_code={result.result.error_code}')
        if key!='plan' and not self.settle():
            raise RuntimeError('Motion stop not confirmed')
        self.interlock()
        return result.result

    def clearance_problem(self, a, b, extra=0.0):
        """Check hard clearance, or an expanded preflight envelope when requested."""
        if not clear_segment(self.grid(), a, b, self.footprint_radius_m + extra):
            return 'Costmap obstacle/unknown/boundary'
        for disk in self.disks:
            if not clear_spills(a,b,self.footprint_radius_m,(disk,),self.spill_margin_m + extra):
                d = segment_distance(disk.x,disk.y,a,b)
                minimum = disk.radius+self.footprint_radius_m+self.spill_margin_m+extra
                return f'spill clearance: center=({disk.x:.3f},{disk.y:.3f}), distance={d:.3f}m, required>{minimum:.3f}m'
        return None

    def clear(self,a,b):
        return self.clearance_problem(a,b) is None

    def plan(self, p):
        """Compute and validate a path, including swept spill clearance."""
        goal=ComputePathToPose.Goal()
        goal.goal=self.pose_msg(p)
        goal.planner_id=self.planner_id
        goal.use_start=False
        try:
            path=self.action('plan',goal).path
        except NoPath:
            if self.active is not None or self.pending is not None:
                raise
            self.interlock()
            return False
        points=[self.pose()[:2]]+[(v.pose.position.x,v.pose.position.y) for v in path.poses]
        return (len(points)>1 and all(math.isfinite(v) for pnt in points for v in pnt)
                and path.header.frame_id==self.map_frame
                and math.dist(points[-1],p[:2])<=self.xy_tolerance_m
                and all(self.clear(a,b) for a,b in zip(points,points[1:])))

    def rotate(self, heading, tolerance):
        """Bounded residual correction; no blind retries without progress."""
        previous = None
        for attempt in range(self.yaw_max_attempts + 1):
            self.interlock()
            p = self.pose()
            error = wrap(heading - p[2])
            self.get_logger().info(
                f'Yaw check {attempt}: target={math.degrees(heading):.2f} deg, '
                f'actual={math.degrees(p[2]):.2f} deg, error={math.degrees(error):.2f} deg')
            if abs(error) <= tolerance:
                return
            if attempt == self.yaw_max_attempts:
                break
            if previous is not None and not yaw_progress_ok(previous, error, self.yaw_min_progress_rad):
                raise RuntimeError(f'Yaw correction not converging: residual={math.degrees(error):.2f} deg')
            if not self.clear(p, p):
                raise RuntimeError('Rotation clearance unavailable')
            previous = error
            goal = Spin.Goal()
            goal.target_yaw = float(error)
            goal.time_allowance.sec = self.spin_timeout_sec
            self.action('spin', goal)
        raise RuntimeError(f'Yaw tolerance exceeded: residual={math.degrees(error):.2f} deg, '
                           f'tolerance={math.degrees(tolerance):.2f} deg')

    def navigate(self, p, near_accept: bool = False):
        """Navigate with existing Nav2 controller and validate final pose.

        near_accept: Nav2 가 시간·회복 한도로 끝나도 멈춘 자리가 nav_near_accept_m 안이면 도착으로 본다 (접근 전용).
        """
        goal=NavigateToPose.Goal()
        goal.pose=self.pose_msg(p)
        tolerance = self.xy_tolerance_m
        try:
            self.action('nav',goal)
        except RuntimeError as exc:
            if not (near_accept and self.nav_near_accept_m > 0.0
                    and str(exc) == 'nav timeout or recovery limit'):
                raise
            self.cancel_confirmed()
            if not self.settle():
                raise
            actual = self.pose()
            error = math.dist(actual[:2], p[:2])
            if error > self.nav_near_accept_m or self.clearance_problem(actual, actual):
                raise
            self.get_logger().warn(f'Nav2 ended early ({exc}) but stopped {error:.3f} m from goal '
                                   f'(<= {self.nav_near_accept_m:.2f} m): accepted as arrived')
            tolerance = max(tolerance, self.nav_near_accept_m)
        actual = self.pose()
        error = math.dist(actual[:2], p[:2])
        self.get_logger().info(f'Position check: target={p}, actual={actual}, error={error:.4f}m')
        if error > tolerance:
            raise RuntimeError(f'Position tolerance exceeded: {error:.4f}m > {tolerance:.4f}m')

    def perform(self, operation: str, target: tuple | None) -> None:
        """Execute one independent operation; no mission or Task state machine."""
        self.interlock()
        if not self.settle():
            raise RuntimeError('Initial stop not confirmed')
        initial = self.pose()
        problem = self.clearance_problem(initial,initial)
        if problem:
            raise InputRejected('Initial footprint clearance unavailable: ' + problem)
        if operation == 'return_home':
            if self.home is None:
                raise RuntimeError('Home pose not configured')
            if not self.clear(self.home,self.home) or not self.plan(self.home):
                raise NoSafeApproach('Home path blocked; no motion issued')
            self.navigate(self.home)
            self.rotate(self.home[2], self.yaw_tolerance_rad)
            if math.dist(self.pose()[:2], self.home[:2]) > self.xy_tolerance_m:
                raise RuntimeError('Home position tolerance exceeded')
            return
        if target is None:
            raise ValueError('Target required')
        if operation == 'approach':
            points = (boundary_candidates(self.spill_bounds, target, self.pose(),
                                          self.approach_radius_m, self.samples)
                      if self.spill_bounds is not None else
                      candidates(target, self.pose(), self.approach_radius_m, self.samples))
            for xy in points:
                self.interlock()
                p=(*xy,math.atan2(target[1]-xy[1],target[0]-xy[0]))
                if (clear_segment(self.grid(),p,p,self.footprint_radius_m+self.xy_tolerance_m)
                        and clear_spills(p,p,self.footprint_radius_m+self.xy_tolerance_m,self.disks,self.spill_margin_m)
                        and self.plan(p)):
                    self.get_logger().info(f'Selected approach pose: {p}')
                    self.navigate(p, near_accept=True)
                    actual = self.pose()
                    self.rotate(math.atan2(target[1]-actual[1], target[0]-actual[0]),
                                self.yaw_tolerance_rad)
                    break
            else:
                raise NoSafeApproach('No safe reachable approach')
        else:
            try:
                if self.spill_bounds is not None:
                    heading, predicted_delta = boundary_rotation(
                        initial, self.spill_bounds, self.radius_m,
                        self.max_rotation_rad, self.max_adjustment_m)
                else:
                    heading, predicted_delta = rotation_adjustment(
                        initial, target, self.radius_m, self.max_rotation_rad, self.max_adjustment_m)
            except ValueError as exc:
                raise InputRejected(str(exc)) from exc
            predicted_end = (initial[0]+predicted_delta*math.cos(heading),
                             initial[1]+predicted_delta*math.sin(heading))
            problem = self.clearance_problem(initial,predicted_end, self.fine_clearance_buffer_m if abs(predicted_delta)>self.min_translation_m else 0.0)
            if problem:
                raise InputRejected('Fine translation blocked before rotation: '+problem)
            self.get_logger().info(f'Fine request: yaw={math.degrees(wrap(heading-initial[2])):.2f}deg, translation={predicted_delta:.3f}m')
            self.rotate(heading,self.fine_yaw_tolerance_rad)
            p=self.pose()
            if self.spill_bounds is not None:
                delta = boundary_translation(p, self.spill_bounds, self.radius_m,
                                             self.lateral_tolerance_m, self.max_adjustment_m)
            else:
                delta = longitudinal_adjustment(p, target, self.radius_m,
                                                self.lateral_tolerance_m, self.max_adjustment_m)
            end=(p[0]+delta*math.cos(p[2]),p[1]+delta*math.sin(p[2]))
            problem = self.clearance_problem(p,end, self.fine_clearance_buffer_m if abs(delta)>self.min_translation_m else 0.0)
            if problem:
                raise InputRejected('Fine translation blocked: '+problem)
            self.get_logger().info(f'Fine translation: {delta:+.3f}m; preflight buffer={self.fine_clearance_buffer_m:.3f}m')
            if abs(delta)>self.min_translation_m:
                goal=DriveOnHeading.Goal() if delta>0 else BackUp.Goal()
                goal.target.x=delta
                goal.speed=self.fine_speed_mps
                goal.time_allowance.sec=self.behavior_timeout_sec
                self.action('forward' if delta>0 else 'back',goal)
            else:
                self.get_logger().info('Fine translation skipped: within minimum motion threshold')
        self.check_work_pose(self.pose(), target, operation)

    def check_work_pose(self, p, target, operation):
        problem = self.clearance_problem(p,p)
        if problem:
            raise RuntimeError('Final footprint clearance unavailable: '+problem)
        d=math.dist(p[:2],target)
        heading=math.atan2(target[1]-p[1],target[0]-p[0])
        tolerance=self.xy_tolerance_m if operation == 'approach' else self.fine_tolerance_m
        desired = self.approach_radius_m if operation == 'approach' else self.radius_m
        maximum = self.approach_max_distance_m if operation == 'approach' else self.max_reach_m
        if operation == 'approach' and self.nav_near_accept_m > tolerance:
            # 접근은 가까이 가는 단계다. 청소 거리는 다음 ADJUST 가 맞추므로 도착 인정 거리만큼 봐준다
            maximum += self.nav_near_accept_m - tolerance
            tolerance = self.nav_near_accept_m
        if self.spill_bounds is not None:
            ref = edge_reference(self.spill_bounds, p, desired)
            d, desired, maximum = ref.actual_m, ref.target_m, maximum - ref.extent_m
            heading = math.atan2(ref.point[1] - p[1], ref.point[0] - p[0])
            self.get_logger().info(f'Boundary distance={d:.4f}m, target={desired:.4f}m')
        if abs(d-desired)>tolerance or d>maximum:
            raise RuntimeError(f'Final distance tolerance exceeded: actual={d:.4f}m, target={desired:.4f}m, tolerance={tolerance:.4f}m, maximum={maximum:.4f}m')
        self.get_logger().info(f'Final work pose={p}, distance={d:.4f}m, yaw_error={math.degrees(wrap(heading-p[2])):.2f}deg')
        if abs(wrap(heading-p[2]))>self.yaw_tolerance_rad:
            raise RuntimeError('Final heading tolerance exceeded')

    def run_operation(self, operation: str, target: tuple | None = None,
                      hazards: tuple[Disk, ...] = ()) -> MotionResult:
        """Local callable for a future adapter; call from a non-callback thread.

        Caller supplies all current hazard disks, including independent spills.
        No hazard is inferred, cleared or replaced by this node.
        Caller must ensure exclusive Nav2 ownership and arm travel posture.
        No operation may run concurrently with an executor spinning this node.
        """
        if self.busy or self.fault:
            return MotionResult(False, False, 'Busy or stop fault latched')
        if operation not in ('approach', 'adjust', 'return_home'):
            return MotionResult(False, False, 'Unknown operation')
        if operation != 'return_home' and (
            target is None or len(target) != 2 or not all(map(math.isfinite, target))
            or not hazards
        ):
            return MotionResult(False, False, 'Finite target and known hazard required')
        if not all(isinstance(d, Disk) for d in hazards):
            return MotionResult(False, False, 'Invalid hazard list')
        if not self.execute:
            return MotionResult(False, False, 'Preview only; execution disabled')
        self.busy = True
        self.motion_issued = False
        self.disks = tuple(hazards)
        self.operation_deadline = time.monotonic() + self.motion_timeout_sec
        try:
            # Report which prerequisite is missing, not just a generic timeout.
            ready_until = min(self.operation_deadline, time.monotonic() + self.readiness_timeout_sec)
            previous_reason = None
            last_report = 0.0
            while True:
                if not rclpy.ok():
                    raise RuntimeError('ROS shutdown during readiness')
                rclpy.spin_once(self, timeout_sec=.05)
                reason = self.readiness_problem()
                if reason is None:
                    self.get_logger().info('READY: clock, odom, scan, costmap, TF, Nav2 actions')
                    break
                if previous_reason is None or time.monotonic() - last_report > 2.0:
                    self.get_logger().warn(f'Waiting for Navigation: {reason}')
                    previous_reason, last_report = reason, time.monotonic()
                if time.monotonic() >= ready_until:
                    raise ReadinessError(f'Navigation readiness timeout: {reason}')
            self.perform(operation, target)
            if not self.settle():
                raise RuntimeError('Stop unconfirmed')
            final_pose = self.pose()
            problem = self.clearance_problem(final_pose,final_pose)
            if problem:
                raise RuntimeError('Final stop footprint clearance unavailable: '+problem)
            if operation == 'return_home':
                if (math.dist(final_pose[:2],self.home[:2]) > self.xy_tolerance_m
                        or abs(wrap(self.home[2]-final_pose[2])) > self.yaw_tolerance_rad):
                    raise RuntimeError('Home pose drifted outside tolerance after settling')
            else:
                self.check_work_pose(final_pose,target,operation)
            return MotionResult(True, True, 'OK', final_pose)
        except (Exception, KeyboardInterrupt) as exc:
            self.get_logger().error(f'Operation failed: {exc or "interrupted"}')
            stopped = False
            try:
                self.cancel_confirmed()
                stopped = self.settle(monitor=False)
            except (Exception, KeyboardInterrupt) as stop_exc:
                self.get_logger().error(f'Stop unconfirmed: {stop_exc}')
            actual_pose = None
            if stopped:
                try:
                    actual_pose = self.pose()
                except Exception as pose_exc:
                    self.get_logger().warn(f'Final pose unavailable: {pose_exc}')
            recoverable = (isinstance(exc, (ReadinessError, NoSafeApproach, InputRejected))
                           and not self.motion_issued and stopped
                           and not self.clock_monitor.reset_detected and not self.fault)
            # 정지가 확인된 실패는 (설정 시) 잠그지 않는다: 누출 대응이 다시 요청할 수 있게 (2026-12-18 재시도 즉시 거절)
            self.fault = not (recoverable or (self.retry_after_stopped_failure and stopped
                                              and not self.clock_monitor.reset_detected))
            if recoverable:
                self.get_logger().warn('No motion issued and stop confirmed; retry only after prerequisites are fixed')
            return MotionResult(False, stopped, str(exc) or 'Interrupted', actual_pose)
        finally:
            self.busy = False


def main(args=None) -> None:
    """Run one standalone command; never start motion by default."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = SpillNavigationNode()
        if not node.execute:
            node.get_logger().info('Preview only: set execute=true after safety checks')
            return
        target = tuple(node.target_xy) if node.target_configured else None
        if not node.hazards_configured:
            node.get_logger().error('Set hazards_configured after confirming all known hazards')
            raise SystemExit(1)
        try:
            hazards = parse_disks(node.hazard_disks)
        except ValueError as exc:
            node.get_logger().error(str(exc))
            raise SystemExit(1) from exc
        result = node.run_operation(node.operation, target, hazards)
        node.get_logger().info(str(result))
        if not result.stopped:
            node.get_logger().error('STOP UNCONFIRMED: pause simulation; no further motion')
        if not result.success:
            raise SystemExit(1)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
