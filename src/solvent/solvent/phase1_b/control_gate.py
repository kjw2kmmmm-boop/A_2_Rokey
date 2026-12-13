"""Simulation command mux. No physical E-stop guarantee; isolate ROS domain."""
import json,time,math
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from .contract import *

class Gate(Node):
    def __init__(self):
        super().__init__('phase1_b_gate'); self.lease=Lease(); self.last_nav=0.; self.measured=None; self.measured_at=0.; self.previous='IDLE'
        self.nav=self.create_publisher(Twist,NAV_AUTH,10)
        self.arm=self.create_publisher(JointState,ARM_AUTH,10)
        self.status=self.create_publisher(String,OWNER_STATE,10)
        self.create_subscription(String,OWNER_REQUEST,self.request,10)
        self.create_subscription(Twist,NAV_RAW,self.on_nav,10)
        self.create_subscription(JointState,ARM_RAW,self.on_arm,10)
        self.create_subscription(JointState,'/m0609/joint_states',self.on_measured,qos_profile_sensor_data)
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
    def request(self,msg):
        try:
            p=json.loads(msg.data)
            self.lease.accept(p['session'],p['owner'],time.monotonic())
        except (ValueError,KeyError,TypeError): return
        self.tick()
    def on_nav(self,msg):
        if self.lease.allowed('NAV',time.monotonic()) and all(math.isfinite(v) for v in (msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)):
            self.last_nav=time.monotonic(); self.nav.publish(msg)
    def on_measured(self,msg):
        names=[f"joint_{i}" for i in range(1,7)]
        try: positions=[msg.position[msg.name.index(n)] for n in names]
        except (IndexError,ValueError): return
        if all(math.isfinite(q) for q in positions):
            self.measured=JointState(name=names,position=positions); self.measured_at=time.monotonic()
    def on_arm(self,msg):
        if self.lease.allowed('ARM',time.monotonic()) and msg.name and len(msg.name)==len(set(msg.name))==len(msg.position) and all(math.isfinite(v) for v in msg.position) and set(msg.name)<=set([f'joint_{i}' for i in range(1,7)]+['finger_joint']):
            self.arm.publish(msg)
    def tick(self):
        now=time.monotonic(); self.lease.expire(now)
        if self.previous=='ARM' and self.lease.owner!='ARM' and self.measured is not None and now-self.measured_at<.5:
            self.measured.header.stamp=self.get_clock().now().to_msg(); self.arm.publish(self.measured)
        self.previous=self.lease.owner
        if not self.lease.allowed('NAV',now) or now-self.last_nav>.3: self.nav.publish(Twist())
        self.status.publish(String(data=json.dumps(dict(session=self.lease.session,owner=self.lease.owner,fault=self.lease.fault))))

def main(args=None):
    rclpy.init(args=args); n=Gate()
    try: rclpy.spin(n)
    finally: n.nav.publish(Twist()); n.destroy_node(); rclpy.try_shutdown()
