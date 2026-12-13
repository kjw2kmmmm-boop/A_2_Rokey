"""Explicit scene setup for the independent B workspace, Isaac Script Editor.
No changes to source USD or team branches. Stop the timeline before prepare_scene.
"""
from pathlib import Path
import sys
import numpy as np


def add_vgroove(stage,robot='/ridgeback'):
    """Only pad geometry/material from Ryu setup; never remove/reactivate robot or camera.
    Existing finger drive settings are preserved. Session layer only.
    """
    from pxr import Gf,Usd,UsdGeom,UsdPhysics,UsdShade
    paths=[f'{robot}/m0609_rg2_d455/{name}' for name in ('left_inner_finger','right_inner_finger')]
    fingers=[stage.GetPrimAtPath(path) for path in paths]
    if not all(f.IsValid() and f.IsActive() and not f.IsInstanceProxy() for f in fingers):
        raise RuntimeError('RG2 finger prims missing or not editable; inspect actual USD')
    if any(stage.GetPrimAtPath(path+'/VGroovePad').IsValid() for path in paths):
        raise RuntimeError('V-groove pads already present; inspect rather than duplicate')
    cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render'])
    xf=[UsdGeom.Xformable(f).ComputeLocalToWorldTransform(Usd.TimeCode.Default()) for f in fingers]
    direction=Gf.Vec3d(xf[1].ExtractTranslation()-xf[0].ExtractTranslation())
    if direction.GetLength()<.001: raise RuntimeError('invalid finger spacing')
    direction.Normalize()
    boxes=[cache.ComputeWorldBound(f).ComputeAlignedRange() for f in fingers]
    if any(box.IsEmpty() for box in boxes): raise RuntimeError('empty finger bounds')
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        mat=UsdShade.Material.Define(stage,robot+'/Looks/Phase1BVGrooveRubber')
        api=UsdPhysics.MaterialAPI.Apply(mat.GetPrim()); api.CreateStaticFrictionAttr().Set(.85); api.CreateDynamicFrictionAttr().Set(.75); api.CreateRestitutionAttr().Set(0.)
        for f,transform,box,sign in zip(fingers,xf,boxes,(1.,-1.)):
            local=transform.GetInverse().TransformDir(direction*sign); local.Normalize()
            center=transform.GetInverse().Transform((box.GetMin()+box.GetMax())*.5)
            path=str(f.GetPath())+'/VGroovePad'
            pad=UsdGeom.Xform.Define(stage,path); UsdGeom.XformCommonAPI(pad).SetTranslate(center+local*.008)
            for name,z,angle in [('WingTop',.006,35.),('WingBot',-.006,-35.)]:
                cube=UsdGeom.Cube.Define(stage,path+'/'+name); cube.CreateSizeAttr(1.); cube.CreateDisplayColorAttr([Gf.Vec3f(.12,.12,.14)])
                api=UsdGeom.XformCommonAPI(cube); api.SetTranslate(Gf.Vec3d(0,0,z)); api.SetRotate(Gf.Vec3f(angle,0,0)); api.SetScale(Gf.Vec3f(.020,.012,.004))
                UsdPhysics.CollisionAPI.Apply(cube.GetPrim()); UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat,UsdShade.Tokens.weakerThanDescendants,'physics')


def prepare_scene(workspace,*,spill_xyz,deck_top_m,deck_half_m,tcp_z_m,geometry_confirmed=False,
                  holster_xy_m=(-.21,.30),inlet_xy_m=(.30,.30),vgroove=True,robot='/ridgeback',
                  floor_path='/World/Floor/Slab',spill_path='/World/Spill',setup_cctv=False,setup_arm=False):
    """Stopped-stage preparation. Explicit geometry confirmation is required.
    Parameters are metres. Source dimensions in README are NOT measurements of latest USD.
    Set setup_cctv/arm only after checking no equivalent publisher/controller exists.
    """
    import omni.timeline
    from pxr import Gf,Usd,UsdGeom
    from isaac_common import usd_utils as usd
    from phase1_b_cleaning import MountedCleaner
    if not geometry_confirmed: raise RuntimeError('inspect deck/TCP/holder/footprint then confirm geometry')
    if omni.timeline.get_timeline_interface().is_playing(): raise RuntimeError('stop timeline first')
    stage=usd.get_stage(); root=Path(workspace).expanduser().resolve()
    if not stage.GetPrimAtPath(robot).IsValid(): raise RuntimeError('open phase1_b_warehouse.usda')
    if not stage.GetPrimAtPath(floor_path).IsValid(): raise RuntimeError('floor missing')
    if len(spill_xyz)!=3 or not np.isfinite(spill_xyz).all(): raise ValueError('invalid spill position')
    asset=root/'isaac_sim/assets/contamination/Viscous_Spill.usda'
    if not asset.is_file(): raise FileNotFoundError(asset)
    if stage.GetPrimAtPath(spill_path).IsValid(): raise RuntimeError('spill prim already exists; use clean scene')
    sys.path.insert(0,str(asset.parent)); from spill_live import install
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        prim=UsdGeom.Xform.Define(stage,spill_path); prim.GetPrim().GetReferences().AddReference(str(asset)); prim.AddTranslateOp().Set(Gf.Vec3d(*map(float,spill_xyz)))
        spill=install(spill_path,floor_path=floor_path)
        if float(spill_xyz[2])<=spill.floor.z: raise ValueError('spill source must be above floor')
        if vgroove: add_vgroove(stage,robot)
        mounted=MountedCleaner(spill,robot,deck_top_m=deck_top_m,deck_half_m=deck_half_m,tcp_z_m=tcp_z_m,holster_xy_m=holster_xy_m,inlet_xy_m=inlet_xy_m)
        if setup_cctv:
            if 'cctv_ros2_bridge' in sys.modules: sys.modules['cctv_ros2_bridge'].setup_cctv_ros2_bridge()
            else: import cctv_ros2_bridge  # first import configures graph
        if setup_arm:
            import phase1_b_isaac as bridge
            bridge.setup_arm_graph(robot)
    return spill,mounted


def start_bridge(spill,mounted,*,camera_prim=None,camera_frame=None):
    """After Play, connect persistent backend; no automatic motion."""
    import phase1_b_isaac as b
    bridge=b.start(spill,robot=mounted.robot,camera_prim=camera_prim,camera_frame=camera_frame,
                   backend_factory=mounted.factory,mounted=mounted)
    return bridge


def inspect_robot(robot='/ridgeback'):
    """Read-only paths/poses for the setup check. No actuation, no stage edits."""
    from pxr import UsdGeom,UsdPhysics
    from isaac_common import articulation_utils as arts,usd_utils as usd
    stage=usd.get_stage(); root=stage.GetPrimAtPath(robot)
    names=[f'joint_{i}' for i in range(1,7)]+['finger_joint']
    joints=arts.require_joints(root,names,UsdPhysics.RevoluteJoint)
    for name,prim in joints.items(): print(name,prim.GetPath(),arts.revolute_joint_info(prim))
    arm_base=arts.joint_frames(joints['joint_1'])['body0']; mount=arts.find_fixed_joint_to(root,arm_base)
    if mount is None: raise RuntimeError('fixed mount missing')
    body=arts.joint_frames(mount)['body0']; print('base body:',body,'world transform:',usd.world_transform(stage,body))
    print('mount:',arts.joint_frames(mount))
    print('cameras:',[str(x.GetPath()) for x in stage.Traverse() if x.IsA(UsdGeom.Camera)])
    print('Measure deck height/half dimensions, link_6 to RG2 grip center and holder clearance in this base frame.')
