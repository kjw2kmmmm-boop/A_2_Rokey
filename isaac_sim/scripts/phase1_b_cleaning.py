"""Persistent cleaning equipment on the navigation robot. Isaac 5.1 simulation only.

Uses Ryu's pinned fixed-joint demo geometry/IK. No replacement gripper, camera,
robot USD, fake puddle or claimed physical grasp/hose simulation. Install stopped;
CLEAN owner alone runs the asynchronous backend. Runtime validation required.
"""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import math
import time
from types import SimpleNamespace
import numpy as np
import clean_floor_demo as d
import clean_floor_plan as p
from isaac_common import articulation_utils as arts, physics_utils as phys, usd_utils as usd

DOCK = '/World/CleanDemo/DockJoint'
ROOT = '/World/CleanDemo'


def finite(values):
    return all(math.isfinite(float(x)) for x in values)


def pose_error(actual, expected):
    """Distance m / rotation rad for two rigid transforms."""
    a,b=np.asarray(actual,float),np.asarray(expected,float)
    if a.shape!=(4,4) or b.shape!=(4,4) or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('invalid transform')
    return float(np.linalg.norm(a[:3,3]-b[:3,3])), math.acos(float(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)/2,-1,1)))


def require_near(actual, expected, label, pos=.025, ang=.15):
    dist,rot=pose_error(actual,expected)
    if dist>pos or rot>ang:
        raise RuntimeError(f'{label}: pose mismatch {dist:.3f} m / {math.degrees(rot):.1f} deg')


def actual_body_pose(stage,path):
    """Use PhysX during Play; stopped stage uses authored transform. No runtime fallback."""
    import omni.timeline
    if not omni.timeline.get_timeline_interface().is_playing():
        return usd.world_transform(stage,path)
    from omni.physx import get_physx_interface
    v=get_physx_interface().get_rigidbody_transformation(str(path))
    if not v or not v.get('ret_val'): raise RuntimeError('PhysX body pose unavailable: '+str(path))
    x,y,z,w=v['rotation']
    m=p.make_pose(tuple(v['position']),(w,x,y,z))
    if not np.isfinite(m).all(): raise RuntimeError('invalid PhysX pose')
    return m


def plan_job(model,params,start_q):
    """Pure NumPy planner: no USD/ROS/Kit calls from worker."""
    plan=p.plan_cleaning(model,params,start_q=start_q)
    if not math.isfinite(plan.duration_sec) or not 0<plan.duration_sec<=135.:
        raise RuntimeError('cleaning plan exceeds phase1 timeout budget')
    gap=p.clearance_report(model,plan,params)
    if gap['deck_clearance_m']<-.005 or gap['floor_clearance_m']<-.005 or gap['holster_penetration_m']>.005:
        raise RuntimeError('planned deck/floor/holster collision: '+str(gap))
    hose=p.hose_report(model,plan,params,samples=150)
    if hose['min_clearance_m']<0 or hose['tautness']>=1.:
        raise RuntimeError('planned hose interference or insufficient length: '+str(hose))
    return plan


class MountedCleaner(d.CleanFloorDemo):
    """Persistent model, one incident per mount. Inherits source geometry helpers only."""
    def __init__(self,spill,robot,*,deck_top_m,deck_half_m,tcp_z_m,holster_xy_m=(-.21,.30),
                 inlet_xy_m=(.30,.30),footprint_radius_m=.68):
        from pxr import Usd,UsdGeom,UsdPhysics
        import omni.timeline
        if omni.timeline.get_timeline_interface().is_playing(): raise RuntimeError('stop timeline before mounting')
        if robot!=d.ROBOT_ROOT: raise ValueError('this adapter expects the pinned /ridgeback model')
        if not finite((deck_top_m,*deck_half_m,tcp_z_m,*holster_xy_m,*inlet_xy_m,footprint_radius_m)) or min(deck_top_m,*deck_half_m,tcp_z_m,footprint_radius_m)<=0:
            raise ValueError('invalid mounting dimensions')
        self.stage=usd.get_stage(); self.spill=spill; self.robot=robot
        if spill.stage!=self.stage: raise ValueError('spill stage mismatch')
        if self.stage.GetPrimAtPath(ROOT).IsValid(): raise RuntimeError('existing CleanDemo; reopen clean scene rather than overwrite')
        root=self.stage.GetPrimAtPath(robot)
        if not root.IsValid(): raise RuntimeError('robot missing')
        names=[f'joint_{i}' for i in range(1,7)]
        self.joint_prims=arts.require_joints(root,names,UsdPhysics.RevoluteJoint)
        infos={n:arts.revolute_joint_info(j) for n,j in self.joint_prims.items()}
        frames=[p.JointFrame(n,infos[n]['pos0'],infos[n]['rot0_wxyz'],infos[n]['pos1'],infos[n]['rot1_wxyz'],infos[n]['axis'],infos[n]['lower_deg'],infos[n]['upper_deg']) for n in names]
        self.arm_base_path=infos['joint_1']['body0']; self.link6_path=infos['joint_6']['body1']
        mount,self.base_path=self._mount(root)
        body=self.stage.GetPrimAtPath(self.base_path)
        if not body.HasAPI(UsdPhysics.RigidBodyAPI) or body.IsInstanceProxy(): raise RuntimeError('base body must be editable rigid body')
        if not self.stage.GetPrimAtPath(self.link6_path).HasAPI(UsdPhysics.RigidBodyAPI): raise RuntimeError('link_6 rigid body missing')
        # Do not let legacy Allegro detection choose a different hand or overwrite D455.
        rg=arts.require_joints(root,['finger_joint'],UsdPhysics.RevoluteJoint)['finger_joint']
        if not rg.HasAPI(UsdPhysics.DriveAPI,'angular'): raise RuntimeError('RG2 finger drive missing')
        limits=arts.revolute_joint_info(rg)
        self.hand_joints={'finger_joint':rg}; self.hand_open={'finger_joint':float(np.clip(0.,limits['lower_deg'],limits['upper_deg']))}
        self.hand_closed={'finger_joint':float(np.clip(30.,limits['lower_deg'],limits['upper_deg']))}
        self.hand_link_paths=[self.link6_path]
        for prim in usd.iter_descendants(root):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI) and any(k in prim.GetName().lower() for k in ('finger','gripper','rg2')):
                self.hand_link_paths.append(str(prim.GetPath()))
        self.model=p.ArmModel(mount,frames,tcp_pose=p.make_pose((0.,0.,float(tcp_z_m))))
        self.base_world=usd.world_transform(self.stage,self.base_path)
        self.params=p.CleanParams(deck_top_m=float(deck_top_m),deck_half_m=tuple(deck_half_m),
            floor_z_m=float(spill.floor.z-self.base_world[2,3]),inlet_xy_m=tuple(inlet_xy_m),
            cart_speed_mps=.10,joint_speed_rad_s=.5,grip_dwell_sec=1.5)
        self.params.holster.center_xy_m=tuple(holster_xy_m)
        self.plan=SimpleNamespace(tool_rest=p.rest_pose(self.params),tool_in_tcp=p.tool_in_tcp_frame(self.params),
                                  segments=[SimpleNamespace(q=[np.zeros(6)])])
        self.attached=False; self.cleaning_on=False; self.t=0.; self.feedback=None; self.feedback_at=0.
        self.holder_path=self.base_path+'/Phase1BCleanHolster'; self.inlet_path=self.base_path+'/Phase1BCleanInlet'
        for path in (self.holder_path,self.inlet_path):
            if self.stage.GetPrimAtPath(path).IsValid(): raise RuntimeError('existing mounted cleaner prim: '+path)
        # Check nominal mounted tool+holder projection; actual full robot/arm folded footprint is operator preflight.
        points=list(p.tool_sample_points(self.plan.tool_rest,self.params.tool))
        for _,size,pose in p.holster_parts(self.params):
            points.extend((pose@np.array([a*size[0]/2,b*size[1]/2,c*size[2]/2,1.]))[:3]
                          for a in (-1,1) for b in (-1,1) for c in (-1,1))
        if max(np.linalg.norm(v[:2]) for v in points)>footprint_radius_m:
            raise RuntimeError('stowed tool/holder exceeds Nav footprint radius; adjust mount')
        # Existing holder may be present in newest USD. Do not hide it without inspection.
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render']); inv=np.linalg.inv(self.base_world)
        lo,hi=map(np.asarray,p.holster_footprint_xy(self.params))
        for prim in usd.iter_descendants(root):
            if not any(k in prim.GetName() for k in d.OLD_HOLDER_NAMES): continue
            box=cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if box.IsEmpty(): continue
            a,b=np.array(box.GetMin()),np.array(box.GetMax())
            corners=np.array([(inv@np.array([x,y,z,1.]))[:2] for x in (a[0],b[0]) for y in (a[1],b[1]) for z in (a[2],b[2])])
            if np.all(corners.max(0)>=lo) and np.all(corners.min(0)<=hi):
                raise RuntimeError('existing holder overlaps new mount: '+str(prim.GetPath()))
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
            UsdGeom.Xform.Define(self.stage,ROOT)
            self._make_holster(); self._make_tool(); self._make_inlet(); self._make_hose()
            self._dock(self.plan.tool_rest)
        self.initial_rest=self.plan.tool_rest.copy(); self.active=False; self.used=False; self.last_visual=0.

    def _make_holster(self):
        from pxr import UsdGeom
        UsdGeom.Xform.Define(self.stage,self.holder_path)
        for name,size,pose in p.holster_parts(self.params):
            g=usd.define_shape(self.stage,self.holder_path+'/'+name,'cube',(1.,1.,1.),color_rgb=d.COLORS['holster'])
            usd.set_matrix_pose(g.GetPrim(),pose@np.diag([*size,1.]))
            phys.add_collision(g.GetPrim())  # collider on existing base rigid body, not a world-fixed obstacle

    def _make_inlet(self):
        from pxr import UsdGeom
        UsdGeom.Xform.Define(self.stage,self.inlet_path)
        radius,height=self.params.inlet_m; x,y=self.params.inlet_xy_m
        for name,size,z,color in (('Flange',(radius*1.8,.008),self.params.deck_top_m+.004,d.COLORS['dark']),('Pipe',(radius,height),self.params.deck_top_m+height/2,d.COLORS['body'])):
            usd.define_shape(self.stage,self.inlet_path+'/'+name,'cylinder',size,(x,y,z),color)

    def _dock(self,relative):
        phys.create_fixed_joint(self.stage,DOCK,self.base_path,str(self.tool_prim.GetPath()),relative)

    def docked(self):
        from pxr import UsdPhysics
        joint=self.stage.GetPrimAtPath(DOCK)
        return bool(joint.IsValid() and UsdPhysics.Joint(joint).GetJointEnabledAttr().Get() and not self.attached)

    def update_feedback(self,q,at):
        self.feedback=np.asarray(q,float).copy() if q is not None else None; self.feedback_at=at

    def measured(self):
        if self.feedback is None or self.feedback.shape!=(6,) or not np.isfinite(self.feedback).all() or time.monotonic()-self.feedback_at>.7:
            raise RuntimeError('fresh measured arm joints required')
        return self.feedback.copy()

    def base_actual(self): return actual_body_pose(self.stage,self.base_path)
    def tool_actual(self): return actual_body_pose(self.stage,str(self.tool_prim.GetPath()))

    def idle_tick(self):
        """Keep visual hose following the mobile chassis, check dock pose before start."""
        from pxr import Usd
        if self.active or self.used or time.monotonic()-self.last_visual<.1: return
        q=self.measured(); base=self.base_actual(); tool=self.tool_actual()
        require_near(tool,base@self.initial_rest,'stowed tool')
        if not self.docked(): raise RuntimeError('dock not engaged')
        self.base_world=base
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()): self._update_hose(q,False,.1)
        self.last_visual=time.monotonic()

    def factory(self,*,spill,robot,base_region,map_pose,start_q):
        if self.used or self.active or robot!=self.robot or spill is not self.spill: raise RuntimeError('cleaner is single use or mismatched')
        self.used=True
        return CleaningBackend(self,base_region,start_q)


class CleaningBackend:
    def __init__(self,m,region,start_q):
        self.m=m; self.params=deepcopy(m.params); self.region=tuple(map(float,region)); self.start_q=np.asarray(start_q,float)
        x0,y0,x1,y1=self.region
        if not finite(self.region) or not (x0<x1 and y0<y1): raise ValueError('invalid fine region')
        self.params.area_x_m=(x0,x1); self.params.area_y_m=(y0,y1)
        self.base=m.base_actual(); self.params.floor_z_m=float(m.spill.floor.z-self.base[2,3]); self.future=None; self.pool=None
        self.started=time.monotonic(); self.last_wall=self.started; self.sim_last=None; self.t=0.; self.settle_since=None; self.done=False; self.stopped=False

    def start(self):
        self.m.measured(); require_near(self.m.tool_actual(),self.base@self.m.initial_rest,'pre-clean dock')
        if not self.m.docked(): raise RuntimeError('tool not docked')
        self.m.active=True; self.pool=ThreadPoolExecutor(max_workers=1); self.future=self.pool.submit(plan_job,self.m.model,self.params,self.start_q.copy())

    def _attach(self,q):
        m=self.m; actual=m.tool_actual(); hand=actual_body_pose(m.stage,m.link6_path)
        require_near(hand,self.base@m.model.link_frames(q)[6],'grasp link')
        require_near(actual,self.base@m.initial_rest,'grasp tool')
        if not m.docked(): raise RuntimeError('dock already released')
        # Disable dock and attach with measured poses in the same Kit callback, no snapping.
        if not phys.set_joint_enabled(m.stage,DOCK,False): raise RuntimeError('dock missing')
        try: m.grasp.attach(hand,actual)
        except Exception:
            phys.set_joint_enabled(m.stage,DOCK,True); raise
        m.attached=True

    def _detach(self):
        m=self.m; actual=m.tool_actual(); require_near(actual,self.base@m.initial_rest,'return to holster')
        # Dock using measured relative pose before release. No simulation step between edits.
        m._dock(np.linalg.inv(m.base_actual())@actual)
        if not m.grasp.release(): raise RuntimeError('grasp release failed')
        m.attached=False

    def poll(self):
        from pxr import Usd
        import omni.timeline
        if self.stopped: return 'FAILED'
        m=self.m; now=time.monotonic(); q_actual=m.measured()
        require_near(m.base_actual(),self.base,'AMR moved during cleaning',pos=.015,ang=.04)
        if self.future is None: raise RuntimeError('planner not started')
        if not self.future.done():
            if now-self.started>30.: raise RuntimeError('cleaning planning timeout')
            return 'RUNNING'
        if self.sim_last is None:
            if np.max(np.abs(q_actual-self.start_q))>.04: raise RuntimeError('arm drifted during planning')
            m.plan=self.future.result(); require_near(m.plan.tool_rest,m.initial_rest,'planned holster',pos=.001,ang=.01)
            m.params=self.params; m.base_world=self.base; self.last_wall=now; self.sim_last=omni.timeline.get_timeline_interface().get_current_time()
        sim_now=omni.timeline.get_timeline_interface().get_current_time(); dt=sim_now-self.sim_last; self.sim_last=sim_now
        if dt<0: raise RuntimeError('simulation time reset')
        dt=min(dt,.1)
        # Advance only when the previous reference is being followed; timeout on stall.
        prev,_=m.plan.sample(self.t); err=float(np.max(np.abs(q_actual-prev)))
        if err>.35: raise RuntimeError('arm tracking error >0.35 rad')
        if err<=.10:
            self.t=min(self.t+dt,m.plan.duration_sec); self.last_wall=now
        elif now-self.last_wall>5.: raise RuntimeError('arm trajectory stalled')
        q,seg=m.plan.sample(self.t)
        with Usd.EditContext(m.stage,m.stage.GetSessionLayer()):
            m._send_joints(q,seg.gripper_closed)
            if seg.tool_attached and not m.attached:
                self._attach(q)
            elif m.attached and not seg.tool_attached:
                self._detach()
            m._update_hose(q_actual,m.attached,dt)
            if seg.cleaning and m.attached:
                head=m.tool_actual()[:3,3]
                # Simulated nozzle only removes liquid near the actual floor; no fictitious planned contact.
                if abs(float(head[2])-float(m.spill.floor.z))<=.035:
                    m.spill.begin_cleaning(float(head[0]),float(head[1]),d.SPILL_RADIUS_M,d.SUCTION_RATE_MPS)
                else: m.spill.end_cleaning()
            else: m.spill.end_cleaning()
        if self.t>=m.plan.duration_sec:
            self.settle_since=self.settle_since or now
            if np.max(np.abs(q_actual-q))<=.04 and m.docked():
                require_near(m.tool_actual(),m.base_actual()@m.initial_rest,'final dock'); self.done=True; return 'COMPLETED'
            if now-self.settle_since>5.: raise RuntimeError('final pose/dock unconfirmed')
        return 'RUNNING'

    def stop(self):
        if self.stopped: return
        self.stopped=True; self.m.active=False; self.m.spill.end_cleaning()
        if self.future is not None: self.future.cancel()
        if self.pool is not None: self.pool.shutdown(wait=False,cancel_futures=True)
        if not self.done:
            from pxr import Usd
            # Never drop an attached tool on abort. Hold measured joints if available.
            q=self.m.measured()
            with Usd.EditContext(self.m.stage,self.m.stage.GetSessionLayer()):
                for i,a in enumerate(q,1): phys.set_revolute_target_rad(self.m.joint_prims[f'joint_{i}'],float(a))
