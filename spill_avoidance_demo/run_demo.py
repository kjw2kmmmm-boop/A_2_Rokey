#!/usr/bin/env python3
"""Isaac-only comparison: CCTV spill avoidance or unmodified Nav2 traversal."""
import argparse
from collections import Counter
import json
import math
import struct
import time
from pathlib import Path
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath, Odometry
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String, Header
from visualization_msgs.msg import Marker, MarkerArray
from solvent_interfaces.msg import SpillDetection
from solvent_interfaces.srv import InjectLeak
from tf2_ros import Buffer, TransformListener
from geometry import (validated, distance, clearance, pad, union, cloud_points,
                      bypass_candidates, visible_marking, box_probe_points, samples,
                      transform_points)
from configure import LAYER, MODES

LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
BODY_RADIUS = 0.68  # Final's conservative footprint radius
MARGIN = 0.10
CHECK_RADIUS = BODY_RADIUS + 0.025  # grid discretization allowance
SUCCESS = GoalStatus.STATUS_SUCCEEDED


class PlanUnavailable(RuntimeError):
    """A completed or rejected planning action, eligible for bounded fallback."""


class ControllerFailure(RuntimeError):
    """A terminal FollowPath failure, eligible for a stopped replan."""


def xy_path(path):
    return [(p.pose.position.x, p.pose.position.y) for p in path.poses]


class Demo(Node):
    def __init__(self, args, spill_center):
        super().__init__('spill_avoidance_demo', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.args, self.center = args, spill_center
        self.expected = pad((*spill_center,*spill_center), args.diameter/2)
        self.boxes = {}
        self.last_seen = 0.0
        self.last_expand = 0.0
        self.spill_invalid = False
        self.odom = None
        self.state = {}
        self.state_at = 0.0
        self.grids = {}
        self.local_verified = False
        self.cloud_sent_at = None
        self.cloud_error_at = 0.0
        self.marking_detail = ''
        self.active = None
        self.result = None
        self.baseline = None
        self.track_enabled = False
        self.track = RosPath()
        self.track.header.frame_id = 'map'
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,self)
        self.plan_client = ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.follow = ActionClient(self,FollowPath,'/follow_path')
        self.inject = self.create_client(InjectLeak,'/leak_scenario/inject')
        self.create_subscription(SpillDetection,'/leak_detector/spill',self.on_spill,20)
        self.create_subscription(String,'/sim/leak_state',self.on_state,10)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        for name in ('global','local'):
            self.create_subscription(Costmap,f'/{name}_costmap/costmap_raw',
                lambda m,n=name:self.grids.__setitem__(n,(m,time.monotonic())),10)
        self.cloud = (self.create_publisher(PointCloud2,'/spill_demo/obstacle_cloud',10)
                      if args.mode == 'avoidance' else None)
        self.layer_clients = {
            name: self.create_client(GetParameters, f'/{name}_costmap/{name}_costmap/get_parameters')
            for name in ('global','local')
        }
        self.markers = self.create_publisher(MarkerArray,'/spill_demo/markers',LATCH)
        self.paths = {n:self.create_publisher(RosPath,'/spill_demo/'+n,LATCH)
                      for n in ('before','after','actual')}
        self.create_timer(0.2,self.tick)

    def on_odom(self,msg):
        self.odom = (msg,time.monotonic())

    def on_state(self,msg):
        try:
            self.state = json.loads(msg.data)
            self.state_at = time.monotonic()
        except (ValueError,TypeError):
            pass

    def on_spill(self,msg):
        if msg.zone != 'floor' or msg.header.frame_id != 'map' or not msg.regions:
            return
        try:
            boxes = [validated((r.x_min_m,r.y_min_m,r.x_max_m,r.y_max_m)) for r in msg.regions]
            if any((b[2]-b[0])>4 or (b[3]-b[1])>4 for b in boxes):
                raise ValueError('unexpected region size')
        except ValueError:
            self.spill_invalid = True
            return
        # Keep full observed envelope (no automatic TTL/clearing in this test).
        merged = self.boxes.get(msg.event_id)
        for b in boxes:
            merged = b if merged is None else union(merged,b)
        old = self.boxes.get(msg.event_id)
        if old is None or any(abs(a-b)>0.01 for a,b in zip(old,merged)):
            self.last_expand = time.monotonic()
        if old is None:
            self.get_logger().info(f'CCTV confirmed {msg.event_id}: {merged}')
        self.boxes[msg.event_id] = merged
        self.last_seen = time.monotonic()
        self.publish_scene()

    def pose(self):
        t = self.tf.lookup_transform('map','base_link',Time())
        pt = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        return pt.x,pt.y,yaw

    def pose_msg(self,p):
        m = PoseStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x,m.pose.position.y = p[:2]
        m.pose.orientation.z = math.sin(p[2]/2)
        m.pose.orientation.w = math.cos(p[2]/2)
        return m

    def padded(self):
        return [pad(b,MARGIN) for b in self.boxes.values()]

    def publish_obstacle_cloud(self):
        """Mark from a robot-centred origin, never the map origin.

        Nav2 Jazzy drops observations when the sensor origin is outside a
        rolling costmap. Keep CCTV bounds fixed in map, transform the cloud
        to base_link at the exact TF stamp on every publish.
        """
        try:
            tf=self.tf.lookup_transform('base_link','map',Time())
            stamp=Time.from_msg(tf.header.stamp)
            age=(self.get_clock().now().nanoseconds-stamp.nanoseconds)/1e9
            if stamp.nanoseconds<=0 or not -0.2<=age<=1.5:
                raise RuntimeError(f'Cloud TF timestamp invalid: age={age:.3f}s')
            t,q=tf.transform.translation,tf.transform.rotation
            pts=transform_points(cloud_points(self.padded()),(t.x,t.y,t.z),(q.x,q.y,q.z,q.w))
            data=b''.join(struct.pack('<fff',*p) for p in pts)
            header=Header(frame_id='base_link',stamp=tf.header.stamp)
            cloud=PointCloud2(header=header,height=1,width=len(data)//12,
                fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1)
                        for i,n in enumerate(('x','y','z'))],
                is_bigendian=False,point_step=12,row_step=len(data),data=data,is_dense=True)
            self.cloud.publish(cloud)
            if self.cloud_sent_at is None:
                self.get_logger().info(f'CLOUD MARKING: frame=base_link, points={cloud.width}, TF age={age:.3f}s')
            self.cloud_sent_at=time.monotonic()
        except Exception as exc:
            now=time.monotonic()
            if now-self.cloud_error_at>=3:
                self.cloud_error_at=now
                self.get_logger().warn(f'CCTV cloud TF/publish unavailable: {exc}')

    def publish_scene(self):
        header=Header(frame_id='map',stamp=self.get_clock().now().to_msg())
        if self.boxes and self.cloud is not None:
            self.publish_obstacle_cloud()
        arr = MarkerArray()
        def marker(i, box, color, z, ns):
            q = Marker(header=header,ns=ns,id=i,type=Marker.CUBE,action=Marker.ADD)
            q.pose.position.x=(box[0]+box[2])/2
            q.pose.position.y=(box[1]+box[3])/2
            q.pose.position.z=z
            q.pose.orientation.w=1.
            q.scale.x=box[2]-box[0]
            q.scale.y=box[3]-box[1]
            q.scale.z=0.025
            q.color.r,q.color.g,q.color.b,q.color.a=color
            arr.markers.append(q)
        for i,b in enumerate(self.boxes.values()):
            if self.args.mode == 'avoidance':
                marker(i,pad(b,MARGIN),(1.,0.15,0.15,0.35),0.035,'safety_margin')
            marker(i,b,(1.,0.06,0.06,0.85),0.065,'cctv_spill')
        gx,gy,_=self.args.goal
        marker(0,(gx-.12,gy-.12,gx+.12,gy+.12),(0.1,1.,0.3,1.),0.08,'goal')
        self.markers.publish(arr)

    def tick(self):
        self.publish_scene()
        if self.track_enabled:
            try:
                p = self.pose()
                if not self.track.poses or math.dist(p[:2],(self.track.poses[-1].pose.position.x,self.track.poses[-1].pose.position.y))>=0.025:
                    self.track.poses.append(self.pose_msg(p))
                    self.track.header.stamp=self.get_clock().now().to_msg()
                    self.paths['actual'].publish(self.track)
            except Exception:
                pass

    def spin(self):
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown')
        rclpy.spin_once(self,timeout_sec=0.05)

    def wait(self, predicate, sec, label):
        deadline=time.monotonic()+sec
        while time.monotonic()<deadline:
            self.spin()
            result=predicate()
            if result:
                return result
        raise RuntimeError('Timeout: '+label)

    def future(self,f,sec,label):
        self.wait(f.done,sec,label)
        return f.result()

    def verify_costmap_mode(self):
        # Reject mismatched launch/runner modes before sending any motion goal.
        for name, client in self.layer_clients.items():
            self.wait(client.service_is_ready, 15, f'{name} costmap parameter service')
            names=['plugins']
            if self.args.mode == 'avoidance':
                names+= [f'{LAYER}.spill.sensor_frame',f'{LAYER}.combination_method']
            request = GetParameters.Request(names=names)
            reply = self.future(client.call_async(request), 10, f'{name} costmap plugins')
            if len(reply.values) != len(names) or reply.values[0].type != ParameterType.PARAMETER_STRING_ARRAY:
                raise RuntimeError(f'Cannot verify {name} costmap plugins')
            present = LAYER in reply.values[0].string_array_value
            if present != (self.args.mode == 'avoidance'):
                raise RuntimeError(f'{name} costmap mode mismatch: restart launch with mode:={self.args.mode}')
            if self.args.mode == 'avoidance':
                sensor,method=reply.values[1:]
                expected=1 if name=='local' else 2
                if (sensor.type!=ParameterType.PARAMETER_STRING or sensor.string_value!='base_link'
                        or method.type!=ParameterType.PARAMETER_INTEGER or method.integer_value!=expected):
                    raise RuntimeError(f'{name} spill layer origin/merge configuration mismatch')
                self.get_logger().info(f'{name} spill layer: sensor_frame=base_link, combination={expected}')

    def ready(self):
        def check():
            try:
                self.pose()
            except Exception:
                return False
            return (self.get_clock().now().nanoseconds>0 and self.odom
                and time.monotonic()-self.odom[1]<1.0
                and self.plan_client.server_is_ready() and self.follow.server_is_ready()
                and self.inject.service_is_ready() and len(self.grids)==2
                and time.monotonic()-self.state_at<3.0)
        self.wait(check,90,'Nav2/TF/Isaac leak service')
        self.verify_costmap_mode()
        if self.state.get('active') is not False:
            raise RuntimeError('Existing spill: clear & restart clean demo')
        if self.boxes or self.spill_invalid:
            raise RuntimeError('Unexpected pre-existing CCTV spill')
        self.get_logger().info('Infrastructure ready; waiting for clean CCTV baseline')
        end=time.monotonic()+self.args.warmup
        while time.monotonic()<end:
            self.spin()
            if self.boxes or self.spill_invalid:
                raise RuntimeError('Unexpected pre-existing CCTV spill')

    def compute(self,p,start_pose=None):
        g=ComputePathToPose.Goal()
        g.goal=self.pose_msg(p)
        g.planner_id='GridBased'
        g.use_start=start_pose is not None
        if start_pose is not None:
            g.start=self.pose_msg(start_pose)
        h=self.future(self.plan_client.send_goal_async(g),10,'planner goal')
        if not h.accepted:
            raise PlanUnavailable('Planner rejected goal')
        r=self.future(h.get_result_async(),30,'planner result')
        path=r.result.path
        if (r.status!=SUCCESS or path.header.frame_id!='map' or len(path.poses)<2
            or math.dist(xy_path(path)[-1],p[:2])>0.12):
            raise PlanUnavailable(
                f'No valid path to {p[:2]}: status={r.status}, '
                f'error={getattr(r.result,"error_code",None)}, '
                f'message={getattr(r.result,"error_msg","")}, poses={len(path.poses)}')
        return path

    def start_follow(self,path):
        g=FollowPath.Goal()
        g.path=path
        g.controller_id='FollowPath'
        g.goal_checker_id='general_goal_checker'
        self.active=self.future(self.follow.send_goal_async(g),10,'controller goal')
        if not self.active.accepted:
            self.active=None
            raise RuntimeError('Controller rejected goal')
        self.result=self.active.get_result_async()

    def done(self):
        if not self.result.done():
            return False
        result=self.result.result()
        self.active=None
        if result.status!=SUCCESS:
            raise ControllerFailure(f'FollowPath failed: status={result.status}, error={result.result.error_code}, message={getattr(result.result,"error_msg","")}')
        return True

    def stopped(self):
        count=0; last=0.; end=time.monotonic()+12
        while time.monotonic()<end:
            self.spin()
            if self.odom is None or self.odom[1]==last:
                continue
            msg,last=self.odom
            t=msg.twist.twist
            quiet=math.hypot(t.linear.x,t.linear.y)<0.025 and abs(t.angular.z)<0.04
            count=count+1 if quiet else 0
            if count>=5:
                return
        raise RuntimeError('Could not confirm stationary robot')

    def cancel(self):
        if self.active is None:
            return
        if not self.result.done():
            self.future(self.active.cancel_goal_async(),10,'cancel goal')
            self.future(self.result,15,'terminal controller state')
        self.active=None
        self.stopped()

    def travel(self,path,allow_spill=False):
        self.start_follow(path)
        start=time.monotonic()
        planned=xy_path(path)
        next_mark_check=0.0
        marking_problem_since=None
        while not self.done():
            self.spin()
            if time.monotonic()-start>self.args.motion_timeout:
                raise RuntimeError('Motion timeout')
            if self.spill_invalid or (self.boxes and not allow_spill):
                raise RuntimeError('Unexpected CCTV detection')
            if self.odom is None or time.monotonic()-self.odom[1]>2:
                raise RuntimeError('Odometry stale')
            if allow_spill:
                cur=self.pose()[:2]
                if time.monotonic()-self.state_at>3 or self.state.get('leaking') is not False:
                    raise RuntimeError('Spill state stale or growing after replan')
                if clearance([cur],self.padded())<=CHECK_RADIUS:
                    raise RuntimeError('Robot approaching registered spill too closely')
                now=time.monotonic()
                if now>=next_mark_check:
                    next_mark_check=now+0.5
                    global_ok,local_ok,visible=self.marking_status()
                    near=clearance([cur],self.padded())<1.4
                    if not global_ok or not local_ok or (near and not visible):
                        if marking_problem_since is None:
                            marking_problem_since=now
                        # Rolling-window edge changes may temporarily precede the
                        # next costmap update; stop immediately near the spill.
                        if near or now-marking_problem_since>=1.0:
                            raise RuntimeError(f'Costmap marking lost: global={global_ok}, local={local_ok}, visible={visible}')
                    else:
                        marking_problem_since=None
                # If the detected envelope expands into the remaining path, stop.
                idx=min(range(len(planned)),key=lambda i:math.dist(cur,planned[i]))
                if clearance([cur]+planned[idx:],self.padded())<=CHECK_RADIUS:
                    raise RuntimeError('Updated region invalidates detour; stop')
        self.stopped()

    def grid_cell(self,name,point):
        msg,received=self.grids[name]
        if time.monotonic()-received>3:
            return None
        x,y=point
        if msg.header.frame_id!='map':
            t=self.tf.lookup_transform(msg.header.frame_id,'map',Time()).transform
            q=t.rotation
            angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            x,y=(math.cos(angle)*x-math.sin(angle)*y+t.translation.x,
                 math.sin(angle)*x+math.cos(angle)*y+t.translation.y)
        m=msg.metadata
        ix=math.floor((x-m.origin.position.x)/m.resolution)
        iy=math.floor((y-m.origin.position.y)/m.resolution)
        if not (0<=ix<m.size_x and 0<=iy<m.size_y):
            return None
        return int(msg.data[iy*m.size_x+ix])

    def fresh_grids(self):
        return all(name in self.grids and time.monotonic()-self.grids[name][1]<3
                   for name in ('global','local'))

    def marking_status(self):
        if not self.fresh_grids():
            self.marking_detail='stale costmap'
            return False, False, 0
        if self.cloud_sent_at is None or time.monotonic()-self.cloud_sent_at>3:
            self.marking_detail='no fresh base_link cloud'
            return False, False, 0
        global_ok=True
        local_ok=True
        visible_count=0
        global_cells=Counter()
        local_cells=Counter()
        for box in self.padded():
            points=box_probe_points(box)
            gv=[self.grid_cell('global',p) for p in points]
            lv=[self.grid_cell('local',p) for p in points]
            global_cells.update(gv)
            local_cells.update(lv)
            global_ok &= 254 in gv
            local_ok &= visible_marking(lv)
            visible_count += sum(v is not None for v in lv)
        self.marking_detail=f"global_cells={dict(global_cells)}, local_cells={dict(local_cells)}"
        if global_ok and local_ok and visible_count:
            self.local_verified = True
        return global_ok, local_ok, visible_count

    def spill_ready(self):
        return (not self.spill_invalid and self.observed_expected()
                and time.monotonic()-self.state_at<3
                and self.state.get('active') is True
                and self.state.get('leaking') is False)

    def check_detour(self,path):
        if not self.spill_ready() or not self.fresh_grids():
            raise RuntimeError('Spill state or costmap became invalid during replan')
        points=[self.pose()[:2]]+xy_path(path)
        gap=clearance(points,self.padded())
        if gap<=CHECK_RADIUS:
            raise PlanUnavailable(f'CCTV clearance {gap:.3f}m <= {CHECK_RADIUS:.3f}m')
        for p in samples(points,0.05):
            cell=self.grid_cell('global',p)
            if cell is None or cell>=253:
                raise PlanUnavailable(f'Global costmap rejects position {p}: cost={cell}')
        return gap

    def plan_via(self,vias):
        # All segments are real Nav2 plans with explicit start poses; no manual
        # straight-line driving or intermediate arrival at unverified targets.
        start=self.pose()
        combined=RosPath()
        combined.header.frame_id='map'
        targets=[(*p, self.args.goal[2]) for p in vias]+[self.args.goal]
        for target in targets:
            waypoint_cost=self.grid_cell('global',target[:2])
            if waypoint_cost is None or waypoint_cost>=253:
                raise PlanUnavailable(f'Waypoint {target[:2]} unavailable: cost={waypoint_cost}')
            segment=self.compute(target,start_pose=start)
            points=xy_path(segment)
            if math.dist(start[:2],points[0])>0.15:
                raise PlanUnavailable('Non-contiguous planner segment')
            if combined.poses and math.dist(xy_path(combined)[-1],points[0])>0.15:
                raise PlanUnavailable('Non-contiguous bypass path')
            combined.poses.extend(segment.poses)
            # Continue from the actual planned segment endpoint, not an assumed target.
            start=(*points[-1],target[2])
        combined.header.stamp=self.get_clock().now().to_msg()
        return combined

    def replan(self,prefer_bypass=False):
        current=self.pose()[:2]
        if clearance([current],self.padded())<=CHECK_RADIUS:
            raise RuntimeError('Robot too close to spill; no blind escape')
        bypass=bypass_candidates(current,self.args.goal[:2],self.padded(),CHECK_RADIUS)
        candidates=bypass+[[]] if prefer_bypass else [[]]+bypass
        failures=[]
        for index,vias in enumerate(candidates):
            if not self.spill_ready():
                raise RuntimeError('Spill state invalid during replan')
            self.get_logger().info(f'REPLAN {index+1}/{len(candidates)}: via={vias}, goal={self.args.goal[:2]}')
            try:
                global_ok,local_ok,_=self.marking_status()
                if not global_ok or not local_ok:
                    raise RuntimeError('Costmap marking lost before replan')
                path=self.plan_via(vias) if vias else self.compute(self.args.goal)
                gap=self.check_detour(path)
                self.get_logger().info(f'REPLAN ACCEPTED: clearance={gap:.3f}m, poses={len(path.poses)}')
                return path
            except PlanUnavailable as exc:
                failures.append(str(exc))
                self.get_logger().warn(f'REPLAN REJECTED: {exc}')
        raise RuntimeError('No safe detour candidate: '+'; '.join(failures))

    def observed_expected(self):
        return any(distance(self.center,b)<=0.7 for b in self.boxes.values())

    def finish_baseline(self, injection_ack, crossed):
        self.stopped()
        self.track_enabled=False
        if math.dist(self.pose()[:2],self.args.goal[:2])>0.12:
            raise RuntimeError('Final pose outside goal tolerance')
        if not injection_ack or not crossed:
            raise RuntimeError('Baseline reached goal but live CCTV spill crossing was not verified')
        self.get_logger().info('PASS BASELINE: CCTV spill crossed, original path completed, goal reached')

    def run(self):
        self.ready()
        self.get_logger().info('STAGE: Go to start waypoint')
        if math.dist(self.pose()[:2],self.args.start[:2])>0.10:
            self.travel(self.compute(self.args.start))
        self.baseline=self.compute(self.args.goal)
        pts=xy_path(self.baseline)
        if clearance(pts,[self.expected])>BODY_RADIUS:
            raise RuntimeError('Baseline misses planned leak; change start/goal/tank')
        if math.dist(self.pose()[:2],self.center)<=self.args.trigger_distance+0.15:
            raise RuntimeError('Start too close to leak trigger; choose farther start')
        self.paths['before'].publish(self.baseline)
        self.track_enabled=True
        self.get_logger().info('BASELINE: yellow path, starting travel')
        self.start_follow(self.baseline)
        start=time.monotonic()
        injected=None
        injection_ack=False
        paused=False
        crossed=False
        while True:
            self.spin()
            if time.monotonic()-start>self.args.motion_timeout:
                raise RuntimeError('Baseline phase timeout')
            if self.odom is None or time.monotonic()-self.odom[1]>2:
                raise RuntimeError('Odometry stale')
            if self.spill_invalid:
                raise RuntimeError('Invalid CCTV region')
            current=self.pose()[:2]
            d=math.dist(current,self.center)
            if injected is None and self.boxes:
                raise RuntimeError('CCTV detected unrelated spill before injection')
            if injected is None and d<=self.args.trigger_distance:
                self.get_logger().info('INJECT: moving robot; request actual Isaac spill')
                req=InjectLeak.Request(tank_id=self.args.tank,diameter_m=self.args.diameter)
                injected=self.inject.call_async(req)
                injection_time=time.monotonic()
            if injected is not None and not injection_ack:
                if injected.done():
                    reply=injected.result()
                    if not reply.success or math.dist((reply.x_m,reply.y_m),self.center)>0.10:
                        raise RuntimeError('Isaac inject failed: '+reply.message)
                    injection_ack=True
                elif time.monotonic()-injection_time>10:
                    raise RuntimeError('Isaac injection acknowledgement timeout')
            if self.boxes and (not self.observed_expected() or any(distance(self.center,b)>0.7 for b in self.boxes.values())):
                raise RuntimeError('CCTV reported another spill; stop')
            if (self.args.mode == 'avoidance' and injected is not None
                    and (self.boxes or d<=self.args.guard_distance)):
                self.get_logger().info('PAUSE: CCTV detection or latency guard; cancel old path')
                self.cancel()
                paused=True
                break
            if self.args.mode == 'baseline' and injection_ack:
                if time.monotonic()-self.state_at>3:
                    raise RuntimeError('Isaac leak state stale')
                # Count only a live map estimate inside an actually detected region.
                # The full original path remains in FollowPath; no spill replan/cancel.
                if (not crossed and self.state.get('active') is True and self.observed_expected()
                        and time.monotonic()-self.last_seen<4.0
                        and clearance([current],self.boxes.values()) == 0.0):
                    crossed=True
                    self.get_logger().info('BASELINE CROSSING: AMR map center inside CCTV spill bounds')
            if self.done():
                if self.args.mode == 'baseline':
                    self.finish_baseline(injection_ack,crossed)
                    return
                raise RuntimeError('Arrived without observed spill and avoidance')
        if not paused:
            raise RuntimeError('Baseline never paused')
        if not injection_ack:
            reply=self.future(injected,10,'injection acknowledgement')
            if not reply.success or math.dist((reply.x_m,reply.y_m),self.center)>0.10:
                raise RuntimeError('Isaac inject failed: '+reply.message)
        # Wait until the physical test spill stops growing. Only CCTV geometry is marked.
        stable_report=0.0
        def stable():
            nonlocal stable_report
            now=time.monotonic()
            if self.spill_invalid:
                raise RuntimeError('Invalid CCTV data')
            if now-stable_report>=3:
                stable_report=now
                self.get_logger().info(
                    f'SPILL CHECK: detected={self.observed_expected()}, '
                    f'camera_age={now-self.last_seen:.1f}s, expansion_age={now-self.last_expand:.1f}s, '
                    f'active={self.state.get("active")}, leaking={self.state.get("leaking")}, '
                    f'state_age={now-self.state_at:.1f}s')
            # Once confirmed during this injection, keep the observed envelope
            # even if the stopped robot temporarily masks the CCTV view. The
            # Isaac spill state must still be fresh and confirm growth stopped.
            return self.spill_ready() and now-self.last_expand>=2.0
        self.get_logger().info('WAIT: confirmed CCTV envelope and stopped spill growth')
        self.wait(stable,self.args.detect_timeout,'confirmed CCTV spill / stable physical spread')
        self.get_logger().info(f'SPILL STABLE: raw={list(self.boxes.values())}, padded={self.padded()}')
        if clearance(pts,self.padded())>CHECK_RADIUS:
            raise RuntimeError('Detected spill did not actually obstruct baseline')
        if clearance([self.pose()[:2]],self.padded())<=CHECK_RADIUS:
            raise RuntimeError('Robot too close to spill; no blind escape')
        # The local costmap is a rolling window: the fixed stop guard may
        # leave the spill entirely outside it. Verify global now, local when visible.
        self.get_logger().info('WAIT: lethal CCTV cells in global and visible local costmap')
        last_report=0.0
        def marked():
            nonlocal last_report
            global_ok,local_ok,visible=self.marking_status()
            now=time.monotonic()
            if now-last_report>=3:
                last_report=now
                self.get_logger().info(f'COSTMAP CHECK: global={global_ok}, local={local_ok}, visible={visible}, {self.marking_detail}')
            return global_ok and local_ok
        self.wait(marked,30,'lethal CCTV marking (global and visible local)')
        self.get_logger().info('COSTMAP CONFIRMED: lethal CCTV obstacle; local verified wherever visible')
        for attempt in range(2):
            detour=self.replan(prefer_bypass=attempt>0)
            self.paths['after'].publish(detour)
            self.get_logger().info(f'DETOUR: green path; same destination (attempt {attempt+1}/2)')
            try:
                self.travel(detour,allow_spill=True)
                break
            except ControllerFailure as exc:
                self.stopped()
                if attempt:
                    raise
                self.get_logger().warn(f'Controller ended with failure; stopped, replanning once: {exc}')
        if not self.spill_ready():
            raise RuntimeError('Spill state invalid at arrival')
        if not self.local_verified:
            raise RuntimeError('Reached goal but local spill registration was never observed')
        if math.dist(self.pose()[:2],self.args.goal[:2])>0.12:
            raise RuntimeError('Final pose outside goal tolerance')
        self.get_logger().info('PASS: detected spill, both costmaps, replanned and reached goal')
        self.track_enabled=False


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--repo',required=True)
    ap.add_argument('--mode',choices=MODES,default='avoidance',
                    help='Isaac-only: avoidance (default) or baseline without CCTV obstacle registration')
    ap.add_argument('--start',type=float,nargs=3,default=(3.1,4.5,0.0))
    ap.add_argument('--goal',type=float,nargs=3,default=(8.2,4.5,0.0))
    ap.add_argument('--tank',default='N_3')
    ap.add_argument('--diameter',type=float,default=1.0)
    ap.add_argument('--trigger-distance',type=float,default=2.9)
    ap.add_argument('--guard-distance',type=float,default=1.9)
    ap.add_argument('--warmup',type=float,default=12.0)
    ap.add_argument('--motion-timeout',type=float,default=240)
    ap.add_argument('--detect-timeout',type=float,default=180)
    ap.add_argument('--execute',action='store_true',help='explicit Isaac-only movement consent')
    a=ap.parse_args()
    if not a.execute:
        ap.error('Use --execute only after confirming Isaac-only, clear scene, folded arm and RViz localization')
    if not all(map(math.isfinite,[*a.start,*a.goal,a.diameter,a.trigger_distance,a.guard_distance,
                                 a.warmup,a.motion_timeout,a.detect_timeout])):
        ap.error('Nonfinite argument')
    if not (0.1<=a.diameter<=1 and a.trigger_distance>a.guard_distance>=1.8
            and a.motion_timeout>0 and a.detect_timeout>0 and a.warmup>=5):
        ap.error('Invalid distance/diameter/timeout')
    p=yaml.safe_load((Path(a.repo).expanduser()/'src/solvent/config/leak_scenario.yaml').read_text())
    p=p['leak_scenario']['ros__parameters']
    i=p['tank_ids'].index(a.tank)
    center=(p['spill_x_m'][i],p['spill_y_m'][i])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node=Demo(a,center)
    status=0
    try:
        node.run()
    except (Exception,KeyboardInterrupt) as e:
        status=1
        node.get_logger().error('FAIL/STOP: '+str(e))
    finally:
        if rclpy.ok():
            try:
                node.cancel()
            except Exception as exc:
                status=1
                node.get_logger().error('Cancel/stop NOT confirmed; pause Isaac immediately: '+str(exc))
    if rclpy.ok():
        node.get_logger().info('RViz evidence remains visible. Ctrl+C to end. Do not restart motion.')
        try:
            while rclpy.ok():
                node.spin()
        except KeyboardInterrupt:
            pass
        node.destroy_node()
        rclpy.try_shutdown()
    return status

if __name__=='__main__':
    raise SystemExit(main())
