"""Simulation-only single-incident supervisor. Original TM remains separately available.

Navigation and cleaning use separate ROS Action servers; Arm and Vision reuse upstream interfaces.
"""
import json
import math
import threading
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from solvent_interfaces.action import MoveArm, SpillNavigation, CleanSpill
from solvent_interfaces.msg import SpillDetection, SpillRegion
from solvent_interfaces.srv import VerifyArea
from .contract import NAV_ACTION,CLEAN_ACTION,OWNER_REQUEST,OWNER_STATE,LEASE_SEC
from .core import Region, bounds, base_bounds, run_scenario


def regions_from(msgs):
    return [Region(m.x_min_m,m.y_min_m,m.x_max_m,m.y_max_m) for m in msgs]


def ros_regions(regions):
    return [SpillRegion(x_min_m=r.xmin,y_min_m=r.ymin,x_max_m=r.xmax,y_max_m=r.ymax) for r in regions]


def stamp_ns(header):
    return header.stamp.sec*1_000_000_000+header.stamp.nanosec


class Supervisor(Node):
    def __init__(self):
        super().__init__('phase1_b')
        self.enabled=self.declare_parameter('enable_motion',False).value
        self.preflight=self.declare_parameter('simulation_preflight_confirmed',False).value
        self.max_age=float(self.declare_parameter('max_detection_age_sec',3.0).value)
        self.padding=float(self.declare_parameter('uncertainty_m',0.01).value)
        self.action_timeout=float(self.declare_parameter('action_timeout_sec',120.0).value)
        self.clean_timeout=float(self.declare_parameter('cleaning_timeout_sec',180.0).value)
        if not all(math.isfinite(v) and v>0 for v in (self.max_age,self.action_timeout,self.clean_timeout)) or not math.isfinite(self.padding) or self.padding<0:
            raise ValueError('invalid phase1 B parameters')
        self.stop_flag=threading.Event(); self.lock=threading.Lock()
        self.worker=None; self.armed=False; self.used=False
        self.incident=''; self.phase='IDLE'; self.events={}; self.fine_header=None; self.coarse_header=None; self.actual_pose=None
        self.bridge_ready=False; self.bridge_configured=False; self.bridge_at=0.; self.bridge_fault=None
        self.session=uuid.uuid4().hex; self.owner="IDLE"; self.owner_ack={}; self.owner_at=0.
        self.status_pub=self.create_publisher(String,'/phase1_b/status',10)
        self.pose_pub=self.create_publisher(PoseStamped,'/master/robot_pose',10)
        self.fine_pub=self.create_publisher(SpillDetection,'/phase1_b/fine_detection',10)
        self.tf_buffer=Buffer(node=self); self.tf_listener=TransformListener(self.tf_buffer,self)
        self.owner_pub=self.create_publisher(String,OWNER_REQUEST,10)
        self.create_subscription(String,OWNER_STATE,self.on_owner,10)
        self.create_subscription(String,'/phase1_b/clean_readiness',self.on_readiness,10)
        self.create_timer(.15,self.heartbeat,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.nav_client=ActionClient(self,SpillNavigation,NAV_ACTION)
        self.clean_client=ActionClient(self,CleanSpill,CLEAN_ACTION)
        self.create_subscription(SpillDetection,'/leak_detector/spill',self.on_spill,10)
        self.arm_client=ActionClient(self,MoveArm,'/arm_control/move_arm')
        self.vision_client=self.create_client(VerifyArea,'/vision/verify_area')
        for name,fn in [('/phase1_b/start',self.start),('/task_manager/start',self.start),
                        ('/phase1_b/stop',self.stop),('/task_manager/stop',self.stop),
                        ('/task_manager/emergency_stop',self.stop)]:
            self.create_service(Trigger,name,fn)
        self.create_timer(.5,self.publish_status)
        self.get_logger().info('Phase1 B idle; explicit start required. Do not run original TM or other controllers.')

    def publish_status(self):
        try:
            tf=self.tf_buffer.lookup_transform('map','base_link',Time())
            pose=PoseStamped(); pose.header=tf.header
            pose.pose.position.x=tf.transform.translation.x; pose.pose.position.y=tf.transform.translation.y; pose.pose.position.z=tf.transform.translation.z
            pose.pose.orientation=tf.transform.rotation; self.pose_pub.publish(pose)
        except TransformException: pass
        msg=String(); msg.data=json.dumps({'incident_id':self.incident,'stage':self.phase,
                                          'simulation_only':True,'assumed_removed':self.phase in ('CLEANING_FINISHED_ASSUMED_REMOVED','RETURN_SAFE','COMPLETED')})
        self.status_pub.publish(msg)
    def state(self,phase):
        self.phase=phase; self.get_logger().info(f'{self.incident}: {phase}'); self.publish_status()
    def check(self):
        if self.stop_flag.is_set() or not rclpy.ok(): raise RuntimeError('stop requested')
        if self.used and (self.bridge_fault or not self.bridge_configured or time.monotonic()-self.bridge_at>2.):
            raise RuntimeError('cleaning equipment/bridge unavailable: '+str(self.bridge_fault or 'heartbeat/readiness lost'))
        if self.owner!='IDLE' and self.owner_ack.get('fault',False): raise RuntimeError('control gate fault')
    def fresh(self,header):
        age=(self.get_clock().now().nanoseconds-stamp_ns(header))/1e9
        return header.frame_id=='map' and stamp_ns(header)>0 and -.1<=age<=self.max_age
    def on_spill(self,msg):
        if msg.zone!='floor' or not msg.event_id or not self.fresh(msg.header): return
        try: rr=regions_from(msg.regions); bounds(rr)
        except ValueError: return
        with self.lock:
            if msg.event_id not in self.events and len(self.events)>=64:
                self.stop_flag.set(); return
            self.events[msg.event_id]=(stamp_ns(msg.header),rr,msg.header)
            if self.worker is not None and self.worker.is_alive() and msg.event_id!=self.incident:
                # Conservative single-incident mode. Multiple views of one spill may also stop;
                # event fusion is deliberately not guessed here.
                self.stop_flag.set()
            if self.armed and not self.used: self.try_start_locked()
    def start(self,req,res):
        with self.lock:
            if not self.enabled or not self.preflight:
                res.success=False; res.message='Motion and verified simulation preflight must be explicitly enabled'; return res
            if not self.bridge_ready or time.monotonic()-self.bridge_at>2.:
                res.success=False; res.message='No fresh configured cleaning backend; supply final backend or explicitly enable legacy demo'; return res
            if self.used or self.armed or self.stop_flag.is_set():
                res.success=False; res.message='Single run only; restart after inspection'; return res
            self.armed=True; self.state('WAIT_DETECTION'); self.try_start_locked()
        res.success=True; res.message='Armed for one fresh CCTV floor detection'; return res
    def try_start_locked(self):
        now=self.get_clock().now().nanoseconds
        fresh=[(k,r,h) for k,(t,r,h) in self.events.items() if 0<=now-t<=self.max_age*1e9]
        if len(fresh)>1:
            self.stop_flag.set(); self.armed=False; self.state('HOLD_MULTIPLE_EVENTS'); return
        if len(fresh)!=1: return
        if not self.bridge_ready or time.monotonic()-self.bridge_at>2.: return
        self.incident,rr,self.coarse_header=fresh[0]; self.used=True; self.armed=False
        self.worker=threading.Thread(target=self.run,args=(rr,),name='phase1_b_worker'); self.worker.start()
    def stop(self,req,res):
        self.stop_flag.set(); self.armed=False
        if not self.worker or not self.worker.is_alive(): self.state('HOLD_STOP_REQUESTED')
        res.success=True; res.message='Stop requested, not a physical stop confirmation'; return res
    def on_readiness(self,msg):
        try:
            p=json.loads(msg.data); self.bridge_configured=p.get('configured') is True; self.bridge_ready=self.bridge_configured and p.get('idle') is True; self.bridge_at=time.monotonic(); self.bridge_fault=p.get('fault')
            if self.used and (self.bridge_fault or not self.bridge_configured): self.stop_flag.set()
        except (ValueError,AttributeError): pass
    def on_owner(self,msg):
        try:
            p=json.loads(msg.data)
            if isinstance(p,dict): self.owner_ack=p; self.owner_at=time.monotonic()
        except ValueError: pass
    def heartbeat(self):
        owner='IDLE' if self.stop_flag.is_set() else self.owner
        self.owner_pub.publish(String(data=json.dumps(dict(session=self.session,owner=owner))))
    def select_owner(self,owner):
        # Wait for acknowledged IDLE before granting a different controller.
        for requested in (['IDLE',owner] if owner!='IDLE' else ['IDLE']):
            self.check(); self.owner=requested; limit=time.monotonic()+4.
            while time.monotonic()<limit:
                self.check()
                ack=self.owner_ack
                if (time.monotonic()-self.owner_at<LEASE_SEC and ack.get('session')==self.session and ack.get('owner')==requested and not ack.get('fault',True)):
                    break
                time.sleep(.03)
            else: raise RuntimeError('control gate acknowledgement missing: '+requested)
    def run(self,rr):
        try:
            run_scenario(self,rr,self.incident)
        except Exception as exc:
            self.stop_flag.set(); self.get_logger().error(str(exc)); self.state('HOLD_OPERATOR_CHECK')
        finally:
            self.owner='IDLE'

    def nav(self,operation,rr):
        self.select_owner('NAV')
        try:
            with self.lock: observed=self.events[self.incident][1]
            q=SpillNavigation.Goal(); q.operation=q.APPROACH if operation=='approach' else q.ADJUST
            q.incident_id=self.incident
            # Observation remains in map after the arm is folded; do not restamp it.
            q.target.header=self.coarse_header if operation=='approach' else self.fine_header
            q.target.point.x,q.target.point.y=bounds(rr).center
            q.hazards=ros_regions([*observed,*rr])
            r=self.call_action(self.nav_client,q,240.)
            if not r.stopped: raise RuntimeError('Navigation stop unconfirmed')
            self.actual_pose=r.actual_pose
            p=r.actual_pose.pose; o=p.orientation
            return (p.position.x,p.position.y,math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z)))
        finally: self.owner='IDLE'
    def wait(self,future,deadline,check_stop=True):
        while not future.done():
            if check_stop:
                self.check()
                if self.owner!='IDLE' and (time.monotonic()-self.owner_at>=LEASE_SEC or self.owner_ack.get('owner')!=self.owner or self.owner_ack.get('session')!=self.session):
                    raise RuntimeError('control lease lost')
            if time.monotonic()>=deadline: raise TimeoutError('ROS request timed out')
            time.sleep(.02)
        return future.result()
    def wait_server(self,client,action=False):
        limit=time.monotonic()+10
        while not (client.server_is_ready() if action else client.service_is_ready()):
            self.check()
            if time.monotonic()>limit: raise RuntimeError('required ROS endpoint unavailable')
            time.sleep(.05)
    def call_action(self,client,goal,timeout):
        self.wait_server(client,True)
        pending=client.send_goal_async(goal); handle=None; result_future=None
        try:
            handle=self.wait(pending,time.monotonic()+10)
            if not handle.accepted: raise RuntimeError('action goal rejected')
            result_future=handle.get_result_async(); result=self.wait(result_future,time.monotonic()+timeout)
            if result.status!=GoalStatus.STATUS_SUCCEEDED or not result.result.success: raise RuntimeError('action failed: '+result.result.message)
            return result.result
        except Exception:
            try:
                if handle is None: handle=self.wait(pending,time.monotonic()+10,False)
                if handle.accepted:
                    if result_future is None: result_future=handle.get_result_async()
                    if not result_future.done(): self.wait(handle.cancel_goal_async(),time.monotonic()+10,False)
                    end=self.wait(result_future,time.monotonic()+20,False)
                    if end.status not in (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_CANCELED,GoalStatus.STATUS_ABORTED): raise RuntimeError('terminal state unknown')
            except Exception as exc: self.get_logger().error(f'STOP UNCONFIRMED: {exc}; pause simulation')
            raise
    def arm(self,operation,rr):
        self.select_owner('ARM')
        try:
            goal=MoveArm.Goal(); goal.pose=goal.POSE_LOOK_DOWN if operation=='look' else goal.POSE_HOME
            goal.incident_id=self.incident; goal.header.frame_id='map'; goal.header.stamp=self.get_clock().now().to_msg(); goal.regions=ros_regions(rr)
            self.call_action(self.arm_client,goal,self.action_timeout)
        finally: self.owner='IDLE'
    def detect(self,rr):
        self.wait_server(self.vision_client)
        req=VerifyArea.Request(); req.incident_id=self.incident; req.attempt=1
        req.header.frame_id='map'; req.header.stamp=self.get_clock().now().to_msg(); req.regions=ros_regions(rr)
        res=self.wait(self.vision_client.call_async(req),time.monotonic()+15)
        # REMAIN is the existing interface's "spill present" meaning, not a post-clean test.
        if not res.success or res.verdict!=res.REMAIN or not self.fresh(res.header):
            raise RuntimeError('no fresh positive D455 detection: '+res.message)
        if stamp_ns(res.header)<=stamp_ns(req.header): raise RuntimeError('D455 observation predates request')
        self.fine_header=res.header
        refined=regions_from(res.remaining); bounds(refined)
        self.fine_pub.publish(SpillDetection(header=res.header,event_id=self.incident,camera_id='d455',zone='floor',regions=ros_regions(refined)))
        return refined
    def clean(self,rr,pose,incident):
        self.select_owner('CLEAN')
        try:
            q=CleanSpill.Goal(); q.incident_id=incident; q.header=self.fine_header
            q.regions=ros_regions(rr); q.actual_pose=self.actual_pose
            self.call_action(self.clean_client,q,self.clean_timeout+20.)
        finally: self.owner='IDLE'


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO); node=Supervisor(); executor=SingleThreadedExecutor(); executor.add_node(node)
    try: executor.spin()
    except KeyboardInterrupt: pass
    finally:
        node.stop_flag.set()
        # Do not destroy the node while a worker is canceling. Keep spinning if possible.
        deadline=time.monotonic()+35
        while node.worker and node.worker.is_alive() and rclpy.ok() and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.1)
        if node.worker and node.worker.is_alive(): node.get_logger().error('Worker not stopped; pause simulation immediately')
        executor.shutdown(); node.destroy_node(); rclpy.try_shutdown()
