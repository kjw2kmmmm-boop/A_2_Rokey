"""Read-only RGB-D/TF diagnostic. No movement and no fabricated TF."""
import time,math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from tf2_ros import Buffer,TransformListener,TransformException

class Probe(Node):
    def __init__(self):
        super().__init__('phase1_b_tf_check'); self.samples={}; self.tf=Buffer(node=self); self.listener=TransformListener(self.tf,self)
        for name,typ in (('rgb',Image),('depth',Image),('camera_info',CameraInfo)):
            self.create_subscription(typ,'/'+name,lambda m,n=name:self.samples.__setitem__(n,m),qos_profile_sensor_data)
    def verify(self):
        if len(self.samples)!=3: raise ValueError('waiting for RGB/depth/CameraInfo')
        a,b,c=[self.samples[x] for x in ('rgb','depth','camera_info')]
        t=Time.from_msg(a.header.stamp); td=Time.from_msg(b.header.stamp)
        if t.nanoseconds<=0 or abs(t.nanoseconds-td.nanoseconds)>50_000_000: raise ValueError('invalid RGB-D timestamps / >50 ms skew')
        age=(self.get_clock().now().nanoseconds-t.nanoseconds)/1e9
        if not -.1<=age<=1.: raise ValueError('RGB timestamp does not match simulation clock')
        if not a.header.frame_id or a.header.frame_id!=b.header.frame_id or a.header.frame_id!=c.header.frame_id: raise ValueError('registered RGB/depth/CameraInfo frame mismatch; verify optical alignment before use')
        if (a.width,a.height)!=(b.width,b.height) or (a.width,a.height)!=(c.width,c.height) or not all(math.isfinite(v) for v in c.k) or min(c.k[0],c.k[4])<=0: raise ValueError('image resolution / intrinsics mismatch')
        if b.encoding not in ('16UC1','mono16','32FC1'): raise ValueError('unsupported depth encoding '+b.encoding)
        self.tf.lookup_transform('map',a.header.frame_id,t)
        self.tf.lookup_transform('base_link',a.header.frame_id,t)
        return a.header.frame_id,age

def main(args=None):
    rclpy.init(args=args); n=Probe(); limit=time.monotonic()+15.; last='no data'; count=0; last_stamp=None
    try:
        while rclpy.ok() and time.monotonic()<limit:
            rclpy.spin_once(n,timeout_sec=.1)
            try:
                frame,age=n.verify(); stamp=Time.from_msg(n.samples['rgb'].header.stamp).nanoseconds
                if stamp!=last_stamp: count+=1; last_stamp=stamp
                if count>=5: print(f'PASS: {count} distinct RGB frames with stamped map/base TF: {frame}; age={age:.3f}s'); return
            except (ValueError,TransformException) as e: last=str(e); count=0
        raise SystemExit('TF/RGB-D preflight FAIL: '+last)
    finally: n.destroy_node(); rclpy.try_shutdown()
