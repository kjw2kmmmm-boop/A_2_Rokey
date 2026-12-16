#!/usr/bin/env python3
"""Single-master, tool-isolated diagnostic: native sensors and sequential wheel motion."""
import argparse
import hashlib
import gc
import json
import math
import socket
import time
from pathlib import Path
from fusion import LiveFusion, FUSION_WHEELS
from v0602b_policy import StopGate, motion_key, stationary, DWELL_S

EXPECTED = {
    'balanced': 'bdd744e88c0521d5587eab27a4071225b75711146023d2bed65f4a786c74b700',
    'candidate': '35761a2c69ea741015a36b44e16a9f49cbb15107b607b82f5c3dfe33ee487130',
    'robot': 'ffd5769c5524bec52d13cdb880d0e7fc4502d33009d37418534fac0df79176ef',
    'warehouse': '68d9f04b5ca483aba9f8e3989f2d9d69ab07a4f2b31d9e74d9e751a0790ac407',
    'navigation': 'e270712e8df07eb8c2012dee0536858487f95546508e9c1c5d7c428c24cb8051',
    'map_yaml': '54f1df1edf5885f8abc49b9655f1b8870dccbcaf8c5de4c8098fa70283e55909',
    'map_png': '1d6c5d58b9901b229fef25a2f48cede085e425a18112bb50e0cdf778dd64bd25',
}
ROOT = '/ridgeback'
BASE = ROOT + '/base_link'
CLOCK = '/ROS2/ROS_Clock'
LIDAR = '/ROS2/ros_lidar'
TREE = '/ROS2/transform_tree_odometry'
DT = 1/120


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--repo', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--token', required=True)
    p.add_argument('--state-port', type=int, default=46303)
    p.add_argument('--stop-port', type=int, default=46304)
    p.add_argument('--wall-timeout-sec', type=float, default=850.)
    a = p.parse_args()
    a.forklift_helper = ''  # Preserve every team facility collider in this port.
    a.out.mkdir(parents=True, exist_ok=True)
    paths = {
        'balanced': a.repo/'isaac_sim/assets/ridgeback_m0609/fourwheel/ridgeback_m0609_v0601r1_balanced.usda',
        'candidate': a.repo/'isaac_sim/assets/ridgeback_m0609/fourwheel/ridgeback_m0609_v0600r2_candidate.usda',
        'robot': a.repo/'isaac_sim/assets/ridgeback_m0609/ridgeback_m0609.usd',
        'warehouse': a.repo/'isaac_sim/scenes/solvent_warehouse.usda',
        'navigation': a.repo/'isaac_sim/scenes/ridgeback_m0609_navigation.usda',
        'map_yaml': a.repo/'maps/solvent_facility/solvent_facility_v2.yaml',
        'map_png': a.repo/'maps/solvent_facility/solvent_facility_v2.png',
    }
    result = {'status': 'FAILED', 'motion_requested': False, 'traffic_permission': False,
              'map_recalibrated': False, 'operating_footprint_approved': False,
              'sensor_samples': 0, 'invalid_sensor_samples': 0, 'packets': 0,
              'diagnostic_scope': 'single_master_plan_motion_without_cleaning_tools',
              'tool_integration_verified': False}
    app = sim = robot = ids = sock = trace = None
    initial = {}
    def checkpoint(step):
        result['last_completed_step'] = step
        temp = a.out/'progress.tmp'
        temp.write_text(json.dumps(result, indent=2, allow_nan=False))
        temp.replace(a.out/'progress.json')
        print('CHECKPOINT:', step, flush=True)
    checkpoint('arguments_parsed')
    try:
        initial = {k: sha(v) for k, v in paths.items()}
        require(initial == EXPECTED, 'Audited source SHA-256 mismatch')
        result['source_sha256'] = initial
        checkpoint('source_hashes_verified')
        from isaacsim import SimulationApp
        app = SimulationApp({'headless': True, 'disable_viewport_updates': True, 'width': 640, 'height': 480})
        checkpoint('simulation_app_ready')
        import numpy as np
        import omni.usd
        import omni.graph.core as og
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
        from isaacsim.core.utils.stage import open_stage, is_stage_loading
        from isaacsim.core.utils.types import ArticulationAction
        # Same composition and placement as the successful V0603a audit.
        scene_file = a.out/'stationary_preview.usda'
        nav = Sdf.Layer.FindOrOpen(str(paths['navigation']))
        layer = Sdf.Layer.CreateNew(str(scene_file.resolve()))
        layer.subLayerPaths = [str(paths[k].resolve()) for k in ('balanced','warehouse')]
        stage = Usd.Stage.Open(layer)
        require(stage is not None, 'Cannot compose preview')
        stage.SetEditTarget(layer)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        for name in ('xformOp:translate', 'xformOp:orient'):
            spec = nav.GetAttributeAtPath(ROOT+'.'+name)
            require(spec and spec.default is not None, 'Missing navigation placement')
            require(stage.GetPrimAtPath(ROOT).GetAttribute(name).Set(spec.default), 'Cannot copy placement')
        for path in ('/V0600PreviewGround', '/FlatGrid', '/World/Physics'):
            q = stage.GetPrimAtPath(path)
            if q and q.IsActive():
                require(q.SetActive(False), 'Cannot deactivate '+path)
        # P-05: record the authored joints before excluding only the two tool
        # assemblies implicated in the previous PhysX warning. This is a test
        # isolation layer, not a repair or approved full operational scene.
        tools = ('/World/mop', '/World/wet_extractor')
        xf = UsdGeom.XformCache(Usd.TimeCode.Default())
        def world_point(path, local):
            if not path:
                return list(map(float, local))
            body = stage.GetPrimAtPath(path)
            require(body and body.IsActive(), 'Missing tool joint body '+path)
            return list(xf.GetLocalToWorldTransform(body).Transform(Gf.Vec3d(*local)))
        tool_report = []
        for path in tools:
            tool = stage.GetPrimAtPath(path)
            joint_prim = stage.GetPrimAtPath(path+'/LockToBaseJoint')
            require(tool and tool.IsActive() and joint_prim and joint_prim.IsA(UsdPhysics.FixedJoint),
                    'Expected tool assembly/joint missing '+path)
            j = UsdPhysics.Joint(joint_prim)
            targets = [list(map(str, rel.GetTargets())) for rel in (j.GetBody0Rel(), j.GetBody1Rel())]
            require(all(len(t)<=1 for t in targets), 'Ambiguous tool joint targets '+path)
            local = [list(map(float, attr.Get())) for attr in (j.GetLocalPos0Attr(), j.GetLocalPos1Attr())]
            anchors = [world_point(t[0] if t else None, v) for t,v in zip(targets,local)]
            tool_report.append({'path':path, 'joint':str(joint_prim.GetPath()),
                'body_targets':targets, 'local_pos_m':local, 'world_anchors_m':anchors,
                'authored_anchor_gap_m':math.dist(*anchors)})
        result['tool_joint_audit']=tool_report
        checkpoint('tool_joint_anchors_recorded')
        del xf, tool, joint_prim, j
        for path in tools:
            require(stage.GetPrimAtPath(path).SetActive(False), 'Cannot isolate '+path)
        for q in stage.Traverse():
            if q.IsA(UsdPhysics.Joint):
                j=UsdPhysics.Joint(q)
                for t in j.GetBody0Rel().GetTargets()+j.GetBody1Rel().GetTargets():
                    require(not any(t.HasPrefix(Sdf.Path(path)) for path in tools),
                            'Active joint still targets isolated tool '+str(q.GetPath()))
        result['isolated_tool_prims']=list(tools)
        # Geometry bounds are diagnostic only (not measured PhysX contact).
        # Preserve the warehouse floor and existing placement unchanged.
        xf = UsdGeom.XformCache(Usd.TimeCode.Default())
        base_xyz = list(xf.GetLocalToWorldTransform(stage.GetPrimAtPath(BASE)).Transform(Gf.Vec3d(0,0,0)))
        result['authored_base_world_xyz_m']=base_xyz
        cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_,
                UsdGeom.Tokens.render,UsdGeom.Tokens.guide,UsdGeom.Tokens.proxy],False,True)
        bounds=[]; missing=[]; inventory=[]
        for root_path in (ROOT,'/World'):
            for q in Usd.PrimRange(stage.GetPrimAtPath(root_path),Usd.TraverseInstanceProxies()):
                if not q.HasAPI(UsdPhysics.CollisionAPI) or UsdPhysics.CollisionAPI(q).GetCollisionEnabledAttr().Get() is False:
                    continue
                try:
                    r=cache.ComputeWorldBound(q).ComputeAlignedRange()
                    if r.IsEmpty(): raise ValueError('empty range')
                    lo,hi=list(map(float,r.GetMin())),list(map(float,r.GetMax()))
                    if not all(math.isfinite(v) for v in lo+hi): raise ValueError('nonfinite range')
                    imageable=UsdGeom.Imageable(q)
                    row={'path':str(q.GetPath()),'type':q.GetTypeName(),'min_xyz_m':lo,'max_xyz_m':hi,'purpose':str(imageable.ComputePurpose()) if imageable else '', 'visibility':str(imageable.ComputeVisibility()) if imageable else '', 'instance_proxy':q.IsInstanceProxy()}
                    inventory.append(row)
                    if root_path==ROOT or all(lo[i]<=base_xyz[i]+1.0 and hi[i]>=base_xyz[i]-1.0 for i in (0,1)):
                        bounds.append({'path':str(q.GetPath()),'min_xyz_m':lo,'max_xyz_m':hi})
                except Exception as exc:
                    missing.append({'path':str(q.GetPath()),'error':repr(exc)})
        (a.out/'authored_nearby_collision_bounds.json').write_text(json.dumps({'scope':'authored AABB, not runtime contacts', 'bounds':bounds,'unmeasured':missing},indent=2,allow_nan=False))
        (a.out/'collision_inventory.json').write_text(json.dumps({'scope':'all active authored robot/world colliders; not runtime contact or a semantic classification','bounds':inventory,'unmeasured':missing},indent=2,allow_nan=False))
        result['forklift_helper_isolation']={'requested':a.forklift_helper,'applied':False,'map_modified':False,'scan_filtered':False}
        if a.forklift_helper:
            # No wildcard, no whole IBC/robot removal, no source edits. Only a
            # positively identified, invisible guide Cube in this solo trial.
            matches=[r for r in inventory if r['path']==a.forklift_helper]
            require(len(matches)==1,'Helper must match one exact active collider from inventory')
            r=matches[0]; q=stage.GetPrimAtPath(a.forklift_helper)
            require(r['path'].startswith('/World/') and r['type']=='Cube' and r['purpose']=='guide' and r['visibility']=='invisible' and not r['instance_proxy'], 'Helper not an invisible non-instanced guide Cube; refuse automatic exclusion')
            require(not q.HasAPI(UsdPhysics.RigidBodyAPI) and not any(x.IsA(UsdPhysics.Joint) or x.HasAPI(UsdPhysics.CollisionAPI) for x in list(Usd.PrimRange(q))[1:]), 'Helper is a rigid body or contains other colliders/joints')
            require(not any('forklift' in str(x.GetPath()).lower() and x.HasAPI(UsdPhysics.RigidBodyAPI) for x in stage.Traverse()),'Forklift present; trial-only isolation forbidden')
            require(UsdPhysics.CollisionAPI(q).GetCollisionEnabledAttr().Set(False),'Cannot isolate exact helper collider')
            result['forklift_helper_isolation'].update(applied=True,evidence=r)
        del cache,xf
        checkpoint('usd_composed_before_native_open')
        def prim(path):
            q = stage.GetPrimAtPath(path)
            require(q and q.IsActive(), 'Missing active prim '+path)
            return q
        # Preserve only native clock, native lidar, and base-to-lidar TF. No controllers or camera graphs.
        keep = {CLOCK, LIDAR, TREE}
        all_graphs = [str(q.GetPath()) for q in stage.Traverse() if q.GetTypeName()=='OmniGraph']
        require(keep.issubset(all_graphs), 'Expected team ROS graphs missing')
        disabled = []
        for path in all_graphs:
            if path not in keep:
                q = stage.GetPrimAtPath(path)
                if q and q.IsActive():
                    require(q.SetActive(False), 'Cannot deactivate graph '+path)
                    disabled.append(path)
        # Disconnect only publisher execution inputs; preserve original base_link -> lidar graph.
        for node, kind in [('PublisherOdometry','ROS2PublishOdometry'),('TFOdom2Robot','ROS2PublishRawTransformTree')]:
            q = prim(TREE+'/'+node)
            require(str(q.GetAttribute('node:type').Get()).endswith(kind), 'Unexpected node type '+node)
            require(q.GetAttribute('inputs:execIn').SetConnections([]), 'Cannot disconnect '+node)
            require(not q.GetAttribute('inputs:execIn').GetConnections(), 'Still connected '+node)
        # Enforce the isolated DDS domain on each existing context.
        for graph in keep:
            q = prim(graph+'/Context')
            require(q.GetAttribute('inputs:useDomainIDEnvVar').Set(True), 'Cannot set context domain')
        allowed_publishers = {CLOCK+'/PublishClock', LIDAR+'/LaserScanPublish', TREE+'/ros2_publish_transform_tree', TREE+'/PublisherOdometry', TREE+'/TFOdom2Robot'}
        for q in stage.Traverse():
            node_type = q.GetAttribute('node:type')
            if node_type and node_type.Get():
                typ = str(node_type.Get())
                if 'ROS2' in typ and ('Publish' in typ or 'Helper' in typ or 'Subscribe' in typ):
                    require(str(q.GetPath()) in allowed_publishers, 'Unexpected active ROS node '+str(q.GetPath()))
        tree = prim(TREE+'/ros2_publish_transform_tree')
        require(list(map(str,tree.GetRelationship('inputs:parentPrim').GetTargets()))==[BASE], 'Unexpected lidar TF parent')
        require(list(map(str,tree.GetRelationship('inputs:targetPrims').GetTargets()))==[BASE+'/lidar_2d'], 'Unexpected lidar TF target')
        require([str(q.GetPath()) for q in stage.Traverse() if q.IsA(UsdPhysics.Scene)]==['/physicsScene'], 'Physics scene mismatch')
        api = PhysxSchema.PhysxSceneAPI(prim('/physicsScene'))
        require(str(api.GetSolverTypeAttr().Get())=='PGS' and int(api.GetTimeStepsPerSecondAttr().Get())==120, 'Physics settings changed')
        require(np.allclose(UsdPhysics.MassAPI(prim(BASE)).GetCenterOfMassAttr().Get(), [-.06780638,-.011052596,.34540063], atol=1e-7), 'CoM changed')
        result['disabled_graphs'] = disabled
        result['retained_graphs'] = sorted(keep)
        result['disconnected_legacy_publishers'] = [TREE+'/PublisherOdometry', TREE+'/TFOdom2Robot']
        # Persist only trial-layer overrides, never the source assets. The native
        # loader must not instantiate the camera or legacy drive graphs at all.
        require(layer.Save(), 'Cannot save isolated trial layer')
        result['prepared_scene_sha256'] = sha(scene_file)
        checkpoint('graphs_filtered_and_scene_saved')
        # Release the standalone USD stage before Kit reopens the same layer.
        del q, tree, api
        stage = None
        layer = None
        nav = None
        gc.collect()
        enable_extension('isaacsim.ros2.bridge')
        enable_extension('isaacsim.sensors.physics')
        from isaacsim.sensors.physics import IMUSensor, _sensor
        checkpoint('native_bridge_enabled')
        for _ in range(10):
            app.update()
        checkpoint('before_native_stage_open')
        require(open_stage(str(scene_file)), 'Open filtered scene failed')
        deadline = time.monotonic()+120
        while is_stage_loading():
            require(time.monotonic()<deadline, 'Stage loading timeout')
            app.update()
        stage = omni.usd.get_context().get_stage()
        require(stage is not None, 'Native stage missing')
        stage.SetEditTarget(stage.GetSessionLayer())
        require({str(q.GetPath()) for q in stage.Traverse() if q.GetTypeName()=='OmniGraph'} == keep,
                'Native active graphs differ from filtered scene')
        for node in ('PublisherOdometry','TFOdom2Robot'):
            require(not prim(TREE+'/'+node).GetAttribute('inputs:execIn').GetConnections(),
                    'Native legacy publisher reconnected '+node)
        require([str(q.GetPath()) for q in stage.Traverse() if q.IsA(UsdPhysics.Scene)] == ['/physicsScene'],
                'Native physics scene mismatch')
        require(sha(scene_file) == result['prepared_scene_sha256'], 'Trial layer unexpectedly changed')
        require(all(not stage.GetPrimAtPath(path).IsActive() for path in tools), 'Tool isolation lost after native open')
        if result['forklift_helper_isolation']['applied']:
            require(UsdPhysics.CollisionAPI(stage.GetPrimAtPath(a.forklift_helper)).GetCollisionEnabledAttr().Get() is False, 'Helper isolation not retained')
        checkpoint('native_stage_open_verified')
        sim = SimulationContext(physics_dt=DT, rendering_dt=DT, stage_units_in_meters=1., physics_prim_path='/physicsScene', set_defaults=False)
        sim.set_simulation_dt(physics_dt=DT, rendering_dt=DT)
        robot = SingleArticulation(ROOT, reset_xform_properties=False)
        base = SingleRigidPrim(BASE, reset_xform_properties=False)
        imu_path = BASE+'/v0543_imu'
        require(not stage.GetPrimAtPath(imu_path).IsValid(), 'IMU path exists')
        imu = IMUSensor(prim_path=imu_path, name='v0543_imu', frequency=120, translation=np.zeros(3), orientation=np.array([1.,0.,0.,0.]), linear_acceleration_filter_size=1, angular_velocity_filter_size=1, orientation_filter_size=1)
        interface = _sensor.acquire_imu_sensor_interface()
        checkpoint('before_physics_reset')
        sim.reset(); sim.play(); robot.initialize(); base.initialize()
        checkpoint('physics_initialized')
        ids = np.array([robot.get_dof_index(n+'_wheel_joint') for n in FUSION_WHEELS], dtype=int)
        sus = np.array([robot.get_dof_index(n+'_v0547_suspension_joint') for n in FUSION_WHEELS],dtype=int)
        require(len(set(ids.tolist()+sus.tolist()))==8 and min(*ids,*sus)>=0, 'Invalid wheel/suspension DOF mapping')
        zero = ArticulationAction(joint_velocities=np.zeros(4), joint_indices=ids)
        origin = np.asarray(base.get_world_pose()[0],dtype=float)
        result['post_reset_origin_xyz_m']=origin.tolist()
        result['reset_displacement_from_authored_m']=float(np.linalg.norm(origin-np.asarray(base_xyz)))
        trace = (a.out/'physical_trace.jsonl').open('w', buffering=1)
        step_index=0
        clock_attr = og.Controller.attribute(CLOCK+'/ReadSimTime.outputs:simulationTime')
        def sample():
            reading = interface.get_sensor_reading(imu_path,use_latest_data=True,read_gravity=True)
            q = np.asarray(robot.get_joint_positions(joint_indices=ids),dtype=float)
            qd = np.asarray(robot.get_joint_velocities(joint_indices=ids),dtype=float)
            row = {'t_sim_s':float(sim.current_time),'imu_valid':int(bool(reading.is_valid)), 'imu_time_s':float(reading.time), 'imu_gz_rad_s':float(reading.ang_vel_z)}
            for i,n in enumerate(FUSION_WHEELS):
                row[n+'_q_rad']=float(q[i]); row[n+'_qd_rad_s']=float(qd[i])
            return row
        def physical_guard(settled):
            nonlocal step_index
            step_index += 1
            pos, quat = base.get_world_pose()
            pos=np.asarray(pos,dtype=float); quat=np.asarray(quat,dtype=float)
            vel=np.asarray(base.get_linear_velocity(),dtype=float); ang=np.asarray(base.get_angular_velocity(),dtype=float)
            qd=np.asarray(robot.get_joint_velocities(joint_indices=ids),dtype=float)
            sq=np.asarray(robot.get_joint_positions(joint_indices=sus),dtype=float)
            require(all(np.isfinite(v).all() for v in (pos,quat,vel,ang,qd,sq)), 'Nonfinite physical state')
            w,x,y,z=quat
            roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)); pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
            drift=float(np.linalg.norm(pos[:2]-origin[:2]))
            checks = {'xy_drift':drift<=(.95 if result['motion_requested'] else .05), 'z_displacement':abs(pos[2]-origin[2])<=.10,
                      'tilt':max(abs(roll),abs(pitch))<=math.radians(5), 'suspension':max(abs(sq))<=.009}
            if settled:
                checks.update({'linear_speed':np.linalg.norm(vel)<=.005,
                    'angular_speed':np.linalg.norm(ang)<=.01, 'wheel_speed':max(abs(qd))<=.0659})
            failed=[k for k,v in checks.items() if not v]
            record={'step':step_index,'sim_time_s':float(sim.current_time),'settled':settled,
                    'position_m':pos.tolist(),'quat_wxyz':quat.tolist(),'linear_mps':vel.tolist(),
                    'angular_rad_s':ang.tolist(),'roll_rad':roll,'pitch_rad':pitch,
                    'xy_drift_m':drift,'z_displacement_m':float(pos[2]-origin[2]),
                    'suspension_m':sq.tolist(),'wheel_rad_s':qd.tolist(),'failed_checks':failed}
            trace.write(json.dumps(record,allow_nan=False)+'\n');trace.flush()
            result['max_xy_drift_m']=max(result.get('max_xy_drift_m',0.),drift)
            result['max_abs_tilt_rad']=max(result.get('max_abs_tilt_rad',0.),abs(roll),abs(pitch))
            result['max_abs_z_displacement_m']=max(result.get('max_abs_z_displacement_m',0.),abs(record['z_displacement_m']))
            result['max_abs_suspension_m']=max(result.get('max_abs_suspension_m',0.),float(max(abs(sq))))
            if failed:
                result['guard_failure_sample']=record
                checkpoint('physical_guard_failed')
                raise RuntimeError('Stationary guard exceeded: '+', '.join(failed))
            return pos,quat
        bias=[]
        for i in range(600):
            require(app.is_running(), 'Application closed')
            robot.apply_action(zero); sim.step(render=True); physical_guard(False)
            if i>=480:
                row=sample()
                require(row['imu_valid'] and math.isfinite(row['imu_gz_rad_s']), 'Invalid settle IMU')
                bias.append(row['imu_gz_rad_s'])
        physical_guard(True)
        arm_ids=np.array([robot.get_dof_index('joint_'+str(i)) for i in range(1,7)],dtype=int)
        require(len(set(arm_ids.tolist()+ids.tolist()+sus.tolist()))==14 and min(arm_ids)>=0,'Arm DOF mapping invalid')
        arm_ref=np.asarray(robot.get_joint_positions(joint_indices=arm_ids),dtype=float)
        require(np.isfinite(arm_ref).all(),'Invalid arm reference')
        result['settled_arm_rad']=arm_ref.tolist()
        estimator=LiveFusion(sample(),sum(bias)/len(bias),straight_only=True)
        checkpoint('stationary_imu_bias_ready')
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sock.bind(('127.0.0.1',a.stop_port)); sock.setblocking(False)
        started=time.monotonic(); last_stamp=-1.; last_send=-1.
        gate=StopGate(); target=[0.]*4; seq=-1; last_wall=None; last_sim=None
        v_cmd=w_cmd=0.; mode='straight'; pivot_origin=None; pivot_sign=0
        nominal=common=linear=rate_filtered=vx_filtered=0.
        curves={'left':[(0.,0.),(.02545,.15),(.08442,.30)],'right':[(0.,0.),(.02568,.15),(.09390,.30)]}
        radius=.0759; track=.551; cmd_count=0
        finish_requested=False
        def clip(v,lo,hi): return max(lo,min(hi,v))
        def heading(quat):
            w,x,y,z=quat
            return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        def motion_row():
            pos,quat=base.get_world_pose()
            pos=np.asarray(pos,dtype=float); h=heading(quat)
            vel=np.asarray(base.get_linear_velocity(),dtype=float)
            ang=np.asarray(base.get_angular_velocity(),dtype=float)
            qd=np.asarray(robot.get_joint_velocities(joint_indices=ids),dtype=float)
            row={'x':float(pos[0]),'y':float(pos[1]),'yaw_rad':h,
                'vx':float(vel[0]*math.cos(h)+vel[1]*math.sin(h)),
                'vy':float(-vel[0]*math.sin(h)+vel[1]*math.cos(h)),'wz':float(ang[2])}
            row.update({n+'_qd_rad_s':float(qd[i]) for i,n in enumerate(FUSION_WHEELS)})
            return row
        row=motion_row()
        with (a.out/'sensor_state.jsonl').open('w',buffering=1) as log, (a.out/'motion_trace.jsonl').open('w',buffering=1) as motion_log:
            while time.monotonic()-started<a.wall_timeout_sec:
                tick_start=time.monotonic()
                require(app.is_running(), 'Application closed')
                elapsed=float(sim.current_time)
                while True:
                    try:data,_=sock.recvfrom(4096)
                    except BlockingIOError:break
                    msg=json.loads(data)
                    if msg.get('token')!=a.token:continue
                    if msg.get('control')=='abort':raise RuntimeError('ROS motion validation aborted')
                    if msg.get('control')=='finish':
                        require(gate.stopping and gate.dwell>=DWELL_S and stationary(row,target) and motion_key(v_cmd,w_cmd) is None,
                                'Finish without continuous confirmed stop')
                        finish_requested=True
                        continue
                    if 'seq' not in msg:continue
                    new_seq=int(msg['seq'])
                    if new_seq<=seq:continue
                    v,w=float(msg['vx']),float(msg['wz'])
                    motion_key(v,w)
                    require(abs(v)<=.050001,'Trial linear speed limit')
                    seq=new_seq;v_cmd,w_cmd=v,w;last_wall=time.monotonic();last_sim=elapsed;cmd_count+=1
                if finish_requested:
                    result['status']='PLAN_MOTION_TEST_COMPLETE'
                    break
                expired=last_wall is None or time.monotonic()-last_wall>.5 or elapsed-last_sim>.5
                if expired and motion_key(v_cmd,w_cmd) is not None:
                    raise RuntimeError('Nonzero command watchdog expired; latched stop')
                v,w=(0.,0.) if expired else (v_cmd,w_cmd)
                key=motion_key(v,w)
                stopped=stationary(row,target)
                if gate.step(key,stopped,DT,elapsed):
                    mode=key[0];pivot_origin=None;pivot_sign=0;vx_filtered=rate_filtered=0.
                    result['motion_requested']=True
                if expired:
                    nominal=common=linear=0.;target=[0.]*4
                elif mode=='pivot':
                    if abs(w)>1e-6 and pivot_origin is None:
                        pivot_origin=(row['x'],row['y']);pivot_sign=1 if w>0 else -1
                    if abs(w)>1e-6:
                        require((1 if w>0 else -1)==pivot_sign,'Pivot sign changed without stop')
                    nrequest=0.
                    if abs(w)>1e-6:
                        sign=1 if w>0 else -1
                        curve=curves['left' if sign>0 else 'right']
                        ff=float(np.interp(abs(w),[x[0] for x in curve],[x[1] for x in curve]))
                        nrequest=sign*clip(ff+1.2*(abs(w)-sign*rate_filtered),0.,.30)
                    nominal+=clip(nrequest-nominal,-.15*DT,.15*DT)
                    diff=nominal*track/(2*radius);scale=min(1.,abs(nominal)/.15)
                    err=0. if pivot_origin is None else (pivot_origin[0]-row['x'])*math.cos(row['yaw_rad'])+(pivot_origin[1]-row['y'])*math.sin(row['yaw_rad'])
                    bound=min(.027*scale,max(0.,(1.452-abs(diff))*radius))
                    common=clip(common+clip(clip(scale*(err-1.2*vx_filtered),-bound,bound)-common,-.04*DT,.04*DT),-bound,bound)
                    target=[common/radius-diff,common/radius+diff,common/radius-diff,common/radius+diff]
                else:
                    linear+=clip(v-linear,-.05*DT,.05*DT)
                    target=[linear/radius]*4
                require(all(map(math.isfinite,target)) and max(map(abs,target))<=1.452+1e-9,'Invalid wheel command')
                robot.apply_action(ArticulationAction(joint_velocities=np.asarray(target),joint_indices=ids))
                sim.step(render=True)
                pos,quat=physical_guard(False)
                prev=row;row=motion_row()
                arm_now=np.asarray(robot.get_joint_positions(joint_indices=arm_ids),dtype=float)
                require(np.isfinite(arm_now).all() and np.max(np.abs(arm_now-arm_ref))<=math.radians(.5),'Arm posture changed during trial')
                if pivot_origin is not None:
                    require(math.hypot(row['x']-pivot_origin[0],row['y']-pivot_origin[1])<=.10,'Pivot excursion >100mm')
                try:
                    estimator.straight_only=(mode=='straight')
                    extra=estimator.step(sample())
                except Exception:
                    result['invalid_sensor_samples']+=1
                    raise
                result['sensor_samples']+=1
                h=prev['yaw_rad']+.5*math.atan2(math.sin(row['yaw_rad']-prev['yaw_rad']),math.cos(row['yaw_rad']-prev['yaw_rad']))
                dx=row['x']-prev['x'];dy=row['y']-prev['y']
                vx_filtered+=DT/(.15+DT)*((dx*math.cos(h)+dy*math.sin(h))/DT-vx_filtered)
                rate_filtered+=DT/(.12+DT)*(extra['pivot_gyro_wz_rad_s']-rate_filtered)
                stamp=float(og.Controller.get(clock_attr))
                require(math.isfinite(stamp) and stamp>=last_stamp,'Native clock invalid or reset')
                last_stamp=stamp
                ready=bool(gate.stopping and gate.dwell>=DWELL_S and stationary(row,target))
                if key is None and ready:pivot_origin=None;pivot_sign=0
                # Record native stamp and actual drive state for independent truth checks.
                motion_log.write(json.dumps({'stamp':stamp,'mode':mode,'cmd_v':v,'cmd_w':w,'target':target,
                    'truth_x':row['x'],'truth_y':row['y'],'truth_yaw':row['yaw_rad'],
                    'stop_ready':ready,'dwell':gate.dwell,'seq':seq},allow_nan=False)+'\n')
                if stamp>0 and stamp-last_send>=.049:
                    x,y,yaw=estimator.pose['pivot_gyro']
                    packet={'token':a.token,'stamp':stamp,'t':stamp,'x':x,'y':y,'yaw':yaw,
                            'vx':extra['pivot_vx_m_s'],'wz':extra['pivot_gyro_wz_rad_s'],
                            'truth_world_xyz':list(map(float,pos)),'truth_quat_wxyz':list(map(float,quat)),
                            'stop_ready':ready,'stop_dwell_s':gate.dwell,'mode':mode,'seq':seq,'target':target}
                    sock.sendto(json.dumps(packet,allow_nan=False).encode(),('127.0.0.1',a.state_port))
                    log.write(json.dumps(packet,allow_nan=False)+'\n')
                    result['packets']+=1;last_send=stamp
                    if result['packets']==1:checkpoint('first_sensor_packet_sent')
                result['motion_starts']=gate.starts
                result['accepted_commands']=cmd_count
                result['final_stop_dwell_s']=gate.dwell
                time.sleep(max(0.,DT-(time.monotonic()-tick_start)))
            else:raise RuntimeError('ROS motion validation timeout')
    except BaseException as exc:
        result['error']=repr(exc)
        print(result['error'],flush=True)
    finally:
        if robot is not None and ids is not None:
            try: robot.apply_action(zero)
            except Exception as exc: result['stop_error']=repr(exc)
        if trace is not None: trace.close()
        if sock is not None: sock.close()
        if sim is not None:
            try: sim.stop()
            except Exception as exc: result['sim_stop_error']=repr(exc)
        result['source_hashes_unchanged']=bool(initial) and all(p.is_file() and sha(p)==initial[k] for k,p in paths.items())
        (a.out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        print(json.dumps(result,indent=2),flush=True)
        print('SUMMARY_SAVED', flush=True)
        if app is not None: app.close()
    return 0 if result['status']=='PLAN_MOTION_TEST_COMPLETE' and result['source_hashes_unchanged'] else 1

if __name__=='__main__':
    raise SystemExit(main())
