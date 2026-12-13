"""Isaac Sim 5.1 Script Editor adapter for B. Requires the original single-master scene.

No custom IDL inside Isaac. Operator must start this explicitly, with the real
SpillController and calibrated camera/TF. Sim-only fixed-joint grip demonstration.
"""
import json
import math
import time
import numpy as np

from isaac_common import articulation_utils as arts, ros2_bridge, sim_loop, usd_utils as usd
from isaac_common.transform_utils import rot_to_quat_wxyz
import clean_floor_demo as demo_lib
import clean_floor_plan as plan_lib


def setup_arm_graph(robot='/ridgeback'):
    """Arm-only graph adapted from upstream valve_sim_setup; no valve edits."""
    stage=usd.get_stage()
    if not stage.GetPrimAtPath(robot).IsValid(): raise RuntimeError('robot prim not found')
    ros2_bridge.enable_extension()
    edits={'create':[('OnTick',ros2_bridge.NODE_ON_TICK),('Context',ros2_bridge.NODE_CONTEXT),
                     ('SimTime',ros2_bridge.NODE_READ_SIM_TIME),('SubCommand','isaacsim.ros2.bridge.ROS2SubscribeJointState'),
                     ('Controller','isaacsim.core.nodes.IsaacArticulationController'),('PubStates','isaacsim.ros2.bridge.ROS2PublishJointState')],
           'connect':[('OnTick.outputs:tick','SubCommand.inputs:execIn'),('Context.outputs:context','SubCommand.inputs:context'),
                      ('SubCommand.outputs:execOut','Controller.inputs:execIn'),('SubCommand.outputs:jointNames','Controller.inputs:jointNames'),
                      ('SubCommand.outputs:positionCommand','Controller.inputs:positionCommand'),
                      ('SubCommand.outputs:velocityCommand','Controller.inputs:velocityCommand'),('SubCommand.outputs:effortCommand','Controller.inputs:effortCommand'),
                      ('OnTick.outputs:tick','PubStates.inputs:execIn'),('Context.outputs:context','PubStates.inputs:context'),
                      ('SimTime.outputs:simulationTime','PubStates.inputs:timeStamp')],
           'values':[('SubCommand.inputs:topicName','/m0609/joint_command'),('Controller.inputs:targetPrim',robot),
                     ('PubStates.inputs:topicName','/m0609/joint_states'),('PubStates.inputs:targetPrim',robot)]}
    ros2_bridge.apply_graph_edits(stage,'/World/Phase1BArmROS',edits)


def wrap(angle): return (angle+math.pi)%(2*math.pi)-math.pi


class Bridge:
    def __init__(self,spill,robot='/ridgeback',camera_prim=None,camera_frame=None,backend_factory=None,allow_demo=False,mounted=None):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState
        from pxr import UsdGeom, UsdPhysics
        self.rclpy=rclpy; self.String=String; self.spill=spill
        self.backend_factory=backend_factory; self.allow_demo=allow_demo; self.backend=None
        self.mounted=mounted; self.mount_fault=None; self.mount_ready=False
        self.owner={}; self.owner_at=0.
        self.stage=usd.get_stage(); self.robot=robot
        if spill.stage!=self.stage: raise ValueError('spill must belong to active stage')
        if allow_demo and demo_lib.ROBOT_ROOT!=robot: raise ValueError('demo robot root mismatch')
        root=self.stage.GetPrimAtPath(robot)
        first=arts.require_joints(root,['joint_1'],UsdPhysics.RevoluteJoint)['joint_1']
        mount=arts.find_fixed_joint_to(root,arts.joint_frames(first)['body0'])
        if mount is None: raise RuntimeError('arm mount missing')
        self.base_path=arts.joint_frames(mount)['body0']
        if bool(camera_prim)!=bool(camera_frame): raise ValueError('both camera_prim and camera_frame are required for optional TF')
        if camera_prim and not self.stage.GetPrimAtPath(camera_prim).IsA(UsdGeom.Camera): raise ValueError('camera prim not found')
        self.camera_prim=camera_prim; self.camera_frame=camera_frame
        self.camera_body=None; self.camera_local=None
        if camera_prim and mounted is not None:
            camera=self.stage.GetPrimAtPath(camera_prim); parent=camera.GetParent()
            while parent.IsValid() and not parent.IsPseudoRoot() and not parent.HasAPI(UsdPhysics.RigidBodyAPI): parent=parent.GetParent()
            if not parent.IsValid() or parent.IsPseudoRoot() or not str(parent.GetPath()).startswith(robot+'/'):
                raise RuntimeError('camera has no robot rigid-body ancestor; use verified external optical TF')
            self.camera_body=str(parent.GetPath())
            self.camera_local=np.linalg.inv(usd.world_transform(self.stage,self.camera_body))@usd.world_transform(self.stage,camera_prim)
        if not rclpy.ok(): rclpy.init()
        self.node=rclpy.create_node('phase1_b_isaac',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.executor=SingleThreadedExecutor(); self.executor.add_node(self.node)
        self.pub=self.node.create_publisher(String,'/phase1_b/clean_status',10)
        self.ready_pub=self.node.create_publisher(String,'/phase1_b/clean_readiness',10)
        self.node.create_subscription(String,'/phase1_b/clean_command',self.on_command,10)
        self.node.create_subscription(String,'/phase1_b/control_state',self.on_owner,10)
        self.node.create_subscription(JointState,'/m0609/joint_states',self.on_joints,qos_profile_sensor_data)
        if camera_prim:
            from tf2_msgs.msg import TFMessage
            self.tf_pub=self.node.create_publisher(TFMessage,'/tf',10)
        self.joints=None; self.joint_time=0.; self.key=None; self.payload=None; self.last_command=0.; self.demo=None
        self.stage_name='IDLE'; self.message=''; self.completed_at=None; self.last_tf=0.; self.last_status=0.; self.last_ready=0.
        self.loop=sim_loop.UpdateLoop(self.tick,name='phase1_b_isaac',only_while_playing=False)
        self.loop.start()

    def on_owner(self,msg):
        try:
            p=json.loads(msg.data)
            if isinstance(p,dict): self.owner=p; self.owner_at=time.monotonic()
        except ValueError: pass

    def authorized(self,p):
        return (time.monotonic()-self.owner_at<1.0 and self.owner.get("owner")=="CLEAN"
                and not self.owner.get("fault",True) and self.owner.get("session")==p.get("session"))

    def on_joints(self,msg):
        names=[f'joint_{i}' for i in range(1,7)]
        try: q=np.array([msg.position[msg.name.index(n)] for n in names],float)
        except (ValueError,IndexError): return
        if np.isfinite(q).all(): self.joints=q; self.joint_time=time.monotonic()

    def report(self):
        if self.key is not None:
            self.pub.publish(self.String(data=json.dumps({'request_id':self.key,'stage':self.stage_name,'message':self.message})))
    def terminal(self,stage,message):
        if self.backend is not None:
            try: self.backend.stop()
            except Exception as exc: stage='FAILED'; message=f'backend stop unconfirmed: {exc}'
        if self.demo is not None:
            self.demo.stop()
            if stage!='COMPLETED' and self.joints is not None and time.monotonic()-self.joint_time<.7:
                from isaac_common import physics_utils as phys
                for i,q in enumerate(self.joints,1): phys.set_revolute_target_rad(self.demo.joint_prims[f"joint_{i}"],float(q))
        self.spill.end_cleaning(); self.stage_name=stage; self.message=message; self.report()
    def on_command(self,msg):
        try:
            p=json.loads(msg.data); key=p['request_id']; operation=p['operation']; stamp=int(p['stamp_ns'])
            if not isinstance(key,str) or not key or len(key)>64: return
            if abs(self.node.get_clock().now().nanoseconds-stamp)>3_000_000_000: return
        except (ValueError,TypeError,KeyError): return
        if self.key is not None and key!=self.key: return  # one incident per bridge
        if self.key==key and self.stage_name in ('COMPLETED','FAILED','CANCELED'): self.report(); return
        if operation=='cancel':
            self.key=key; self.terminal('CANCELED','simulation command sequence stopped; physical state must be inspected'); return
        if operation!='start' or not self.authorized(p): return
        self.last_command=time.monotonic()
        if self.key is None:
            self.key=key; self.payload=p; self.stage_name='PREPARING'; self.report()

    def prepare(self):
        import omni.timeline
        if not omni.timeline.get_timeline_interface().is_playing(): raise RuntimeError('Isaac must already be playing')
        if self.joints is None or time.monotonic()-self.joint_time>.7: raise RuntimeError('fresh arm JointState missing')
        if bool(self.spill.root.GetAttribute('spill:leaking').Get()) or self.spill.model.born:
            raise RuntimeError('stop spill emission and let falling drops settle before cleaning')
        if self.spill.model.landed<=0: raise RuntimeError('no live spill deposited')
        x0,y0,x1,y1=map(float,self.payload['base_region']); mx,my,myaw=map(float,self.payload['map_pose'])
        if not all(math.isfinite(v) for v in (x0,y0,x1,y1,mx,my,myaw)): raise ValueError('non-finite cleaning input')
        if not (x0<x1 and y0<y1): raise ValueError('invalid region')
        if not self.authorized(self.payload): raise RuntimeError('CLEAN owner unavailable')
        base=self.mounted.base_actual() if self.mounted is not None else usd.world_transform(self.stage,self.base_path)
        if math.hypot(base[0,3]-mx,base[1,3]-my)>.05 or abs(wrap(math.atan2(base[1,0],base[0,0])-myaw))>.07:
            raise RuntimeError('Map/World or actual base pose mismatch; calibrate before run')
        if abs(base[2,0])+abs(base[2,1])>.02: raise RuntimeError('base is not level')
        q=self.joints.copy()
        if self.mounted is not None and (self.mount_fault or not self.mount_ready): raise RuntimeError(self.mount_fault or "mounted cleaner not ready")
        if self.backend_factory is not None:
            # Team final backend is responsible for planning/feedback and stop; no demo reach limits.
            self.backend=self.backend_factory(spill=self.spill,robot=self.robot,base_region=(x0,y0,x1,y1),map_pose=(mx,my,myaw),start_q=q)
            self.backend.start(); self.stage_name='RUNNING'; self.last_command=time.monotonic(); self.report(); return
        if not self.allow_demo: raise RuntimeError('team cleaning backend not supplied; demo is disabled')
        # Only legacy demo has these limits; never modify Nav V4.1 to fit the demo.
        if not (.80<=x0<x1<=1.08 and -.28<=y0<y1<=.28): raise ValueError('outside legacy demo envelope; use final team backend')
        params=plan_lib.CleanParams(area_x_m=(x0,x1),area_y_m=(y0,y1),floor_z_m=float(self.spill.floor.z-base[2,3]),
                                    cart_speed_mps=.10,joint_speed_rad_s=.5,grip_dwell_sec=1.5)
        self.demo=demo_lib.CleanFloorDemo(self.spill,params=params,start_q=q)
        if not np.allclose(self.demo.base_world,base,atol=.02): raise RuntimeError('base changed during planning')
        # Check documented deck/floor and hose metrics. No full environment collision certification.
        gap=plan_lib.clearance_report(self.demo.model,self.demo.plan,params)
        if gap['deck_clearance_m']<-.005 or gap['floor_clearance_m']<-.005: raise RuntimeError('planned deck/floor collision')
        hose=plan_lib.hose_report(self.demo.model,self.demo.plan,params,samples=150)
        if hose['min_clearance_m']<0.: raise RuntimeError('planned hose clearance negative')
        self.stage_name='RUNNING'; self.demo.start(); self.last_command=time.monotonic(); self.report()

    def publish_tf(self):
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        if self.mounted is not None:
            from phase1_b_cleaning import actual_body_pose
            base=self.mounted.base_actual(); cam=actual_body_pose(self.stage,self.camera_body)@self.camera_local
        else:
            base=usd.world_transform(self.stage,self.base_path); cam=usd.world_transform(self.stage,self.camera_prim)
        # USD camera is -Z forward/+Y up. ROS optical is +Z forward/+Y down.
        t=np.linalg.inv(base)@cam@np.diag([1.,-1.,-1.,1.]); q=rot_to_quat_wxyz(t[:3,:3])
        m=TransformStamped(); m.header.frame_id='base_link'; m.child_frame_id=self.camera_frame
        m.header.stamp=self.node.get_clock().now().to_msg()
        m.transform.translation.x,m.transform.translation.y,m.transform.translation.z=map(float,t[:3,3])
        m.transform.rotation.w,m.transform.rotation.x,m.transform.rotation.y,m.transform.rotation.z=map(float,q)
        self.tf_pub.publish(TFMessage(transforms=[m]))

    def tick(self,dt):
        import omni.timeline
        now=time.monotonic()
        self.executor.spin_once(timeout_sec=0.)
        if self.mounted is not None:
            self.mounted.update_feedback(self.joints,self.joint_time)
            if self.key is None and not self.mount_fault:
                self.mount_ready=False
                if self.joints is not None and now-self.joint_time<.7 and omni.timeline.get_timeline_interface().is_playing():
                    try:
                        self.mounted.idle_tick(); self.mount_ready=self.mounted.docked()
                    except Exception as exc:
                        self.mount_fault=str(exc); self.node.get_logger().error('Mounted cleaner fault: '+self.mount_fault)
        if self.camera_prim and now-self.last_tf>.05 and omni.timeline.get_timeline_interface().is_playing():
            try: self.publish_tf(); self.last_tf=now
            except Exception as exc:
                self.mount_fault='camera TF failed: '+str(exc)
                self.node.get_logger().error(self.mount_fault)
                if self.key is not None and self.stage_name not in ('COMPLETED','FAILED','CANCELED'): self.terminal('FAILED',self.mount_fault)
                self.camera_prim=None
        if now-self.last_ready>.5:
            self.ready_pub.publish(self.String(data=json.dumps(dict(configured=(self.mount_ready and not self.mount_fault) if self.mounted is not None else (self.backend_factory is not None or self.allow_demo),idle=self.key is None,backend='mounted_ryu' if self.mounted is not None else ('team' if self.backend_factory is not None else ('legacy_demo' if self.allow_demo else 'missing')),fault=self.mount_fault))))
            self.last_ready=now
        if self.key is None: return
        try:
            if self.stage_name=='PREPARING': self.prepare()
            if self.stage_name in ('PREPARING','RUNNING','SETTLING') and not self.authorized(self.payload): raise RuntimeError('CLEAN lease expired')
            if self.stage_name=='RUNNING':
                if now-self.last_command>2.: raise RuntimeError('task heartbeat lost')
                if not omni.timeline.get_timeline_interface().is_playing(): raise RuntimeError('timeline paused during cleaning')
                if time.monotonic()-self.joint_time>.7: raise RuntimeError('joint feedback stale')
                if self.backend is not None:
                    status=self.backend.poll()
                    if status=='COMPLETED':
                        self.backend.stop(); self.backend=None
                        self.spill.reset(); self.terminal('COMPLETED','team backend confirmed motion complete; removal assumed')
                    elif status!='RUNNING': raise RuntimeError('team backend failed: '+str(status))
                    if now-self.last_status>.25: self.report(); self.last_status=now
                    return
                if self.demo.t<self.demo.plan.duration_sec:
                    if not self.demo.loop.running: raise RuntimeError('upstream cleaning loop stopped early')
                    # Coarse tracking guard, actual final pose also checked below.
                    target,_=self.demo.plan.sample(self.demo.t)
                    if np.max(np.abs(self.joints-target))>.35: raise RuntimeError('arm tracking error exceeds guard')
                else:
                    self.stage_name='SETTLING'; self.completed_at=now
            if self.stage_name=='SETTLING':
                if now-self.last_command>2. or time.monotonic()-self.joint_time>.7: raise RuntimeError('feedback or heartbeat lost while settling')
                target,_=self.demo.plan.sample(self.demo.plan.duration_sec)
                if np.max(np.abs(self.joints-target))<=.04 and not self.demo.attached and not self.demo.loop.running:
                    # Explicit phase1 assumption: erase any visual residue, no post-clean vision.
                    self.spill.reset(); self.terminal('COMPLETED','motion sequence ended; spill removal assumed for phase1 B')
                elif now-self.completed_at>5.: raise RuntimeError('final joint pose or tool release not confirmed')
        except Exception as exc: self.terminal('FAILED',str(exc))
        if now-self.last_status>.25: self.report(); self.last_status=now

    def close(self):
        if self.stage_name not in ('IDLE','COMPLETED','FAILED','CANCELED'): self.terminal('CANCELED','operator closed bridge')
        self.loop.stop(); self.executor.shutdown(); self.node.destroy_node()


def start(spill,robot='/ridgeback',camera_prim=None,camera_frame=None,backend_factory=None,allow_demo=False,mounted=None):
    return Bridge(spill,robot,camera_prim,camera_frame,backend_factory,allow_demo,mounted)
