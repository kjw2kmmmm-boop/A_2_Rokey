"""ROS Action boundary; retain original Nav worker spin and private Isaac JSON."""
import json,math,time,threading,uuid
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from solvent_interfaces.action import SpillNavigation,CleanSpill
from solvent.nav.spill_navigation_node import SpillNavigationNode
from solvent.nav.spill_geometry import Disk
from .core import Region,base_bounds
from .contract import *

def regions_from(msgs):
    return [Region(m.x_min_m,m.y_min_m,m.x_max_m,m.y_max_m) for m in msgs]

def stamp_ns(h): return h.stamp.sec*10**9+h.stamp.nanosec

def pose_tuple(p):
    q=p.pose.orientation
    if not all(math.isfinite(v) for v in (q.x,q.y,q.z,q.w)) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.01: raise ValueError("invalid pose quaternion")
    return p.pose.position.x,p.pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

class ControlledNav(SpillNavigationNode):
    def __init__(self,check): self.owner_check=check; super().__init__()
    def interlock(self): self.owner_check(); super().interlock()

class Server(Node):
    def __init__(self,kind):
        super().__init__('phase1_b_'+kind+'_server'); self.kind=kind
        self.owner='NAV' if kind=='nav' else 'CLEAN'; self.owner_state={}; self.owner_at=0.
        self.lock=threading.Lock(); self.busy=False; self.fault=False
        self.enabled=self.declare_parameter('enable_motion',False).value
        self.preflight=self.declare_parameter('simulation_preflight_confirmed',False).value
        self.padding=float(self.declare_parameter('uncertainty_m',.01).value)
        self.max_age=float(self.declare_parameter('target_snapshot_max_age_sec',120.).value)
        self.timeout=float(self.declare_parameter('cleaning_timeout_sec',180.).value)
        if not all(math.isfinite(v) and v>0 for v in (self.max_age,self.timeout)) or not math.isfinite(self.padding) or self.padding<0: raise ValueError('invalid config')
        self.group=ReentrantCallbackGroup()
        self.create_subscription(String,OWNER_STATE,self.on_owner,10,callback_group=self.group)
        if kind=='clean':
            self.pub=self.create_publisher(String,CLEAN_COMMAND,10); self.statuses={}
            self.create_subscription(String,CLEAN_STATUS,self.on_status,10,callback_group=self.group)
        typ,name=(SpillNavigation,NAV_ACTION) if kind=='nav' else (CleanSpill,CLEAN_ACTION)
        self.server=ActionServer(self,typ,name,execute_callback=self.execute,goal_callback=self.goal,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.group)
    def on_owner(self,msg):
        try:
            p=json.loads(msg.data)
            if isinstance(p,dict): self.owner_state=p; self.owner_at=time.monotonic()
        except ValueError: pass
    def allowed(self): return self.enabled and self.preflight and not self.fault and time.monotonic()-self.owner_at<LEASE_SEC and self.owner_state.get('owner')==self.owner and not self.owner_state.get('fault',True)
    def goal(self,req):
        with self.lock:
            if self.busy or not self.allowed(): return GoalResponse.REJECT
            self.busy=True; return GoalResponse.ACCEPT
    def check(self,g):
        if g.is_cancel_requested or not self.allowed() or not rclpy.ok(): raise RuntimeError('canceled or control lease unavailable')
    def valid_header(self,h):
        age=(self.get_clock().now().nanoseconds-stamp_ns(h))/1e9
        return h.frame_id=='map' and stamp_ns(h)>0 and -.1<=age<=self.max_age
    def execute(self,g):
        typ=SpillNavigation if self.kind=='nav' else CleanSpill
        result=typ.Result()
        try:
            self.check(g)
            if self.kind=='nav': self.do_nav(g,result)
            else: self.do_clean(g,result)
            self.check(g)
            if not result.success: raise RuntimeError(result.message)
            g.succeed()
        except Exception as e:
            result.success=False; result.message=str(e); self.fault=True
            if g.is_cancel_requested: g.canceled()
            else: g.abort()
        finally:
            with self.lock: self.busy=False
        return result
    def do_nav(self,g,r):
        q=g.request
        if not self.valid_header(q.target.header) or not q.incident_id or not all(math.isfinite(v) for v in (q.target.point.x,q.target.point.y)): raise ValueError('invalid/stale map observation')
        op={q.APPROACH:'approach',q.ADJUST:'adjust'}.get(q.operation)
        if not op: raise ValueError('invalid operation')
        regions=regions_from(q.hazards)
        if not regions: raise ValueError('hazards required')
        node=ControlledNav(lambda:self.check(g)); node.execute=True
        try:
            g.publish_feedback(SpillNavigation.Feedback(stage=op))
            out=node.run_operation(op,(q.target.point.x,q.target.point.y),tuple(Disk(*v.disk(self.padding)) for v in regions))
            r.success=out.success and out.stopped; r.stopped=out.stopped; r.message=out.message
            if out.actual_pose is not None: r.actual_pose=node.pose_msg(out.actual_pose)
            else: r.success=False
        finally: node.destroy_node()
    def on_status(self,msg):
        try:
            p=json.loads(msg.data); k=p['request_id']
            if isinstance(k,str) and len(k)<=64:
                with self.lock:
                    if len(self.statuses)<64 or k in self.statuses: self.statuses[k]=(time.monotonic(),p)
        except (ValueError,TypeError,KeyError): pass
    def send(self,p):
        self.pub.publish(String(data=json.dumps(dict(p,stamp_ns=self.get_clock().now().nanoseconds),allow_nan=False)))
    def do_clean(self,g,r):
        q=g.request
        if not self.valid_header(q.header) or not self.valid_header(q.actual_pose.header) or not q.incident_id: raise ValueError('invalid cleaning frame/stamp')
        pose=pose_tuple(q.actual_pose); box=base_bounds(regions_from(q.regions),pose); key=uuid.uuid4().hex
        cmd=dict(request_id=key,incident_id=q.incident_id,operation='start',base_region=box.as_list(),map_pose=list(pose),observation_stamp_ns=stamp_ns(q.header),session=self.owner_state.get('session'))
        end=time.monotonic()+self.timeout; stage=''
        try:
            while time.monotonic()<end:
                self.check(g); self.send(cmd)
                with self.lock: at,p=self.statuses.get(key,(0,{}))
                if time.monotonic()-at<2.:
                    s=p.get('stage','')
                    if s!=stage: g.publish_feedback(CleanSpill.Feedback(stage=s)); stage=s
                    if s=='COMPLETED': r.success=True; r.message=p.get('message',''); return
                    if s in ('FAILED','CANCELED'): raise RuntimeError(p.get('message','cleaning failed'))
                time.sleep(.2)
            raise TimeoutError('cleaning timed out')
        except Exception:
            end=time.monotonic()+5.
            while time.monotonic()<end:
                self.send(dict(cmd,operation='cancel'))
                with self.lock: at,p=self.statuses.get(key,(0,{}))
                if time.monotonic()-at<2. and p.get('stage') in ('FAILED','CANCELED','COMPLETED'): break
                time.sleep(.2)
            else: self.get_logger().error('CLEAN STOP UNCONFIRMED; pause simulation')
            raise

def serve(kind,args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO); n=Server(kind); ex=MultiThreadedExecutor(num_threads=3); ex.add_node(n)
    try: ex.spin()
    except KeyboardInterrupt: pass
    finally:
        n.fault=True; ex.shutdown(); n.destroy_node(); rclpy.try_shutdown()

def nav_main(args=None): serve('nav',args)
def clean_main(args=None): serve('clean',args)
