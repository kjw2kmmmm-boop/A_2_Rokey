"""Isaac-only physical AMR driver. ROS dedicated collision-filtered velocity topic -> four angular velocities.
The existing scene's /odom, /scan and TF are retained for Nav2 preflight.
No simulator pose or ground-truth velocity enters the wheel command law.
"""
import hashlib
import math
import time
from pathlib import Path
from collections import deque

from play_config import PHYSICAL_CMD_TOPIC
from fourwheel_control import Drive, WHEELS

ROOT='/ridgeback'
BASE=ROOT+'/base_link'
ARM=ROOT+'/m0609_rg2_d455'
GROUND='/World/Floor/Slab'
EXPECTED_SHA='ffd5769c5524bec52d13cdb880d0e7fc4502d33009d37418534fac0df79176ef'

def check_asset(repo):
    with (repo/'isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd').open('rb') as f:
        if hashlib.file_digest(f,'sha256').hexdigest()!=EXPECTED_SHA:
            raise RuntimeError('Four-wheel source USD differs from audited model')

def prepare(stage):
    from pxr import Gf, Sdf, Usd, UsdPhysics, PhysxSchema
    def prim(p):
        q=stage.GetPrimAtPath(p)
        if not q.IsValid() or not q.IsActive():raise RuntimeError('Missing active '+p)
        return q
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        root=prim(ROOT)
        links={BASE}|{ROOT+'/'+w+s for w in WHEELS for s in ('_wheel','_v0547_carrier')}
        actual={str(q.GetPath()) for q in Usd.PrimRange(root) if q.HasAPI(UsdPhysics.RigidBodyAPI)}
        if actual!=links:raise RuntimeError('Unexpected physical link set: '+str(actual))
        joints={ROOT+'/'+w+s for w in WHEELS for s in ('_wheel_joint','_v0547_suspension_joint')}
        for name,expected in [('isaac:physics:robotJoints',joints),('isaac:physics:robotLinks',links)]:
            if set(map(str,root.GetRelationship(name).GetTargets()))!=expected:raise RuntimeError('Bad articulation metadata '+name)
        if [str(q.GetPath()) for q in stage.Traverse() if q.IsA(UsdPhysics.Scene)]!=['/physicsScene']:
            raise RuntimeError('Unexpected physics scene set')
        phys=PhysxSchema.PhysxSceneAPI(prim('/physicsScene'))
        if int(phys.GetTimeStepsPerSecondAttr().Get())!=120 or str(phys.GetSolverTypeAttr().Get())!='PGS':
            raise RuntimeError('Physics configuration mismatch')
        if not UsdPhysics.CollisionAPI(prim(GROUND)).GetCollisionEnabledAttr().Get():
            raise RuntimeError('Warehouse floor collider disabled')
        if list(map(str,prim(GROUND).GetRelationship('material:binding:physics').GetTargets()))!=[ROOT+'/V0600WheelMaterial']:
            raise RuntimeError('Floor physics material mismatch')
        for w in WHEELS:
            joint=UsdPhysics.RevoluteJoint.Get(stage,ROOT+'/'+w+'_wheel_joint')
            if not joint or str(joint.GetAxisAttr().Get())!='Y':raise RuntimeError('Wheel axis '+w)
            if not UsdPhysics.CollisionAPI(prim(ROOT+'/'+w+'_wheel/tire_convex_diag')).GetCollisionEnabledAttr().Get():
                raise RuntimeError('Wheel collider disabled '+w)
        # Disable any remaining graph that could write articulation commands.
        # Preserve LiDAR, odometry, TF and clock graphs. Trim dead target
        # relationship paths on remaining publisher nodes.
        excluded=(ARM,ROOT+'/FixedJoint_Base_M0609',ROOT+'/world',ROOT+'/dummy_base_x',ROOT+'/dummy_base_y','/World/mop','/World/wet_extractor')
        def dead(t):
            q=str(t);return any(q==p or q.startswith(p+'/') for p in excluded)
        disabled=set()
        for q in list(stage.Traverse()):
            a=q.GetAttribute('node:type')
            kind=str(a.Get()) if a and a.IsValid() else ''
            if 'ArticulationController' in kind or 'ROS2Subscribe' in kind or 'DifferentialController' in kind:
                graph=q.GetParent()
                while graph and graph.GetTypeName()!='OmniGraph' and not graph.IsPseudoRoot():graph=graph.GetParent()
                if not graph or graph.IsPseudoRoot():raise RuntimeError('Unknown actuator graph '+str(q.GetPath()))
                disabled.add(str(graph.GetPath()))
        for path in disabled:prim(path).SetActive(False)
        for q in list(stage.Traverse()):
            if q.IsA(UsdPhysics.Joint):
                j=UsdPhysics.Joint(q)
                if any(dead(t) for t in j.GetBody0Rel().GetTargets()+j.GetBody1Rel().GetTargets()):
                    raise RuntimeError('Joint still targets excluded body '+str(q.GetPath()))
            for rel in q.GetRelationships():
                if rel.GetName()=='physics:filteredPairs' or rel.GetName().startswith('inputs:'):
                    targets=rel.GetTargets()
                    if any(dead(t) for t in targets):rel.SetTargets([t for t in targets if not dead(t)])
        print('Four-wheel scene validated; disabled actuator graphs:',sorted(disabled),flush=True)

class Runtime:
    def __init__(self,stage):
        import numpy as np
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from geometry_msgs.msg import Twist
        from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, RigidPrim
        from isaacsim.core.utils.types import ArticulationAction
        from isaacsim.sensors.physics import IMUSensor, _sensor
        self.np=np;self.action=ArticulationAction
        self.robot=SingleArticulation(ROOT,reset_xform_properties=False)
        self.base=SingleRigidPrim(BASE,reset_xform_properties=False)
        opts=dict(reset_xform_properties=False,track_contact_forces=True,disable_stablization=False,contact_filter_prim_paths_expr=[GROUND])
        self.wheel_views=[RigidPrim(prim_paths_expr=ROOT+'/'+n+'_wheel',name='patrol_contact_'+n,max_contact_count=64,**opts) for n in WHEELS]
        self.chassis=RigidPrim(prim_paths_expr=BASE,name='patrol_chassis_contact',**opts)
        self.imu_path=BASE+'/patrol_fourwheel_imu'
        self.imu=IMUSensor(prim_path=self.imu_path,name='patrol_fourwheel_imu',frequency=120,translation=np.zeros(3),orientation=np.array([1.,0.,0.,0.]),linear_acceleration_filter_size=1,angular_velocity_filter_size=1,orientation_filter_size=1)
        self.interface=_sensor.acquire_imu_sensor_interface()
        self.context=Context();rclpy.init(context=self.context)
        self.node=rclpy.create_node('patrol_fourwheel_drive',context=self.context)
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node)
        self.sub=self.node.create_subscription(Twist,PHYSICAL_CMD_TOPIC,self.command,10)
        self.cmd=(0.,0.,0.);self.last_cmd=None
        self.drive=Drive();self.ids=None;self.sus=None;self.subscription=None
        self.samples=deque(maxlen=120);self.t=0.;self.bias=0.;self.ready=False;self.error=None
        self.last_log=0.
    def command(self,msg):
        # Ignore any command before the stationary gate has passed.
        if self.ready:
            self.cmd=(msg.linear.x,msg.linear.y,msg.angular.z);self.last_cmd=time.monotonic()
    def start(self):
        import omni.physx
        self.robot.initialize();self.base.initialize()
        for view in self.wheel_views+[self.chassis]:view.initialize()
        np=self.np
        self.ids=np.array([self.robot.get_dof_index(n+'_wheel_joint') for n in WHEELS],dtype=int)
        self.sus=np.array([self.robot.get_dof_index(n+'_v0547_suspension_joint') for n in WHEELS],dtype=int)
        if self.robot.num_dof!=8 or set(np.concatenate([self.ids,self.sus]))!=set(range(8)):
            raise RuntimeError('Expected exactly 8 physical AMR DOF')
        self.origin=np.asarray(self.base.get_world_pose()[0],dtype=float).copy()
        self.subscription=omni.physx.get_physx_interface().subscribe_physics_step_events(self.step)
    def spin(self):
        self.executor.spin_once(timeout_sec=0.)
        if self.error:raise RuntimeError(self.error)
    def apply(self,values):
        self.robot.apply_action(self.action(joint_velocities=self.np.asarray(values,dtype=float),joint_indices=self.ids))
    def step(self,dt):
        try:self._step(float(dt))
        except Exception as exc:
            self.error=repr(exc);self.drive.reset()
            try:self.apply([0.]*4)
            except Exception:pass
    def _step(self,dt):
        if self.error:return
        np=self.np
        if not math.isclose(dt,1/120,abs_tol=1e-5):raise RuntimeError('Unexpected physics dt '+str(dt))
        self.t+=dt
        r=self.interface.get_sensor_reading(self.imu_path,use_latest_data=True,read_gravity=True)
        valid=bool(r.is_valid) and math.isfinite(float(r.ang_vel_z))
        qd=np.asarray(self.robot.get_joint_velocities(joint_indices=self.ids))
        sq=np.asarray(self.robot.get_joint_positions(joint_indices=self.sus))
        pos,quat=self.base.get_world_pose()
        linear=np.asarray(self.base.get_linear_velocity());angular=np.asarray(self.base.get_angular_velocity())
        if not all(np.isfinite(v).all() for v in (qd,sq,pos,quat,linear,angular)):raise RuntimeError('Nonfinite physical state')
        w,x,y,z=quat
        tilt=math.degrees(math.acos(max(-1.,min(1.,1.-2*(x*x+y*y)))))
        if tilt>5 or max(map(abs,sq))>.009 or np.linalg.norm(linear)>.5 or np.linalg.norm(angular)>1.5:
            raise RuntimeError('Physical excursion guard')
        if not self.ready:
            self.apply([0.]*4)
            if self.t>=5.:
                loads=[float(v.get_contact_force_matrix(dt=dt)[0,0,2]) for v in self.wheel_views]
                chassis=float(self.chassis.get_contact_force_matrix(dt=dt)[0,0,2])
                stopped=(valid and max(map(abs,qd))<=.0658762 and np.linalg.norm(linear)<=.005 and abs(float(r.ang_vel_z))<=.01 and tilt<=.5 and max(map(abs,sq))<.00775 and min(loads)>1. and max(loads)/min(loads)<=1.2 and abs(sum(loads)-175*9.81)<=.1*175*9.81 and abs(chassis)<=1.)
                if stopped:self.samples.append(float(r.ang_vel_z))
                else:self.samples.clear()
                if len(self.samples)==120 and self.t>=15.:
                    self.bias=math.fsum(self.samples)/len(self.samples);self.ready=True
                    print('Four-wheel stationary gate PASS; loads=',loads,'gyro bias=',self.bias,flush=True)
                elif self.t>25.:raise RuntimeError('Four-wheel stationary gate failed')
            return
        if not valid:raise RuntimeError('Invalid native IMU during motion')
        stale=self.last_cmd is None or time.monotonic()-self.last_cmd>.5
        if stale:
            self.drive.reset();targets=[0.]*4
        else:targets=self.drive.step(*self.cmd,float(r.ang_vel_z)-self.bias,dt)
        self.apply(targets)
        if self.t-self.last_log>=1.:
            self.last_log=self.t
            print('FOURWHEEL',round(self.t,2),'cmd',self.cmd,'target',list(map(lambda x:round(x,4),targets)),'encoder',qd.tolist(),'imu_wz',float(r.ang_vel_z)-self.bias,flush=True)
    def close(self):
        self.subscription=None
        if self.ids is not None:
            try:self.apply([0.]*4)
            except Exception:pass
        self.executor.shutdown()
        self.node.destroy_node()
        if self.context.ok():self.context.shutdown()
