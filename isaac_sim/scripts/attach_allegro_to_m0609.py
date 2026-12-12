"""
M0609 끝단(link_6)에서 기존 RG2 + angle_bracket 을 완전히 비활성화하고,
Allegro Hand 를 물리적으로 안정하게 장착한 뒤 손등(palm_link)에 RSD455 를 재장착하는 스크립트.

Isaac Sim Script Editor 실행 방법:
    import importlib, importlib.util
    spec = importlib.util.spec_from_file_location('attach_allegro_to_m0609', '/home/rokey/A_2_Rokey/isaac_sim/scripts/attach_allegro_to_m0609.py')
    a = importlib.util.module_from_spec(spec); spec.loader.exec_module(a)
    a.attach()
"""
import os
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

ALLEGRO_USD_URL = (
    'https://omniverse-content-production.s3-us-west-2.amazonaws.com/'
    'Assets/Isaac/5.1/Isaac/Robots/WonikRobotics/AllegroHand/allegro_hand.usd'
)
LOCAL_RSD455_USD = '/home/rokey/A_2_Rokey/isaac_sim/assets/Collected_main_robot/robot/rsd455/rsd455.usd'
RG2_AND_BRACKET_KEYWORDS = (
    'rg2', 'onrobot', 'knuckle', 'finger',
    'quick_changer', 'gripper_body', 'gripper_center',
    'angle_bracket', 'realsense_d455',
)


def _find_m0609_link6(stage):
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName() == 'joint_6':
            targets = UsdPhysics.RevoluteJoint(prim).GetBody1Rel().GetTargets()
            if targets:
                return stage.GetPrimAtPath(targets[0])
    raise RuntimeError('스테이지에서 M0609 의 joint_6 / link_6 을 찾지 못했습니다.')


def _disable_rg2_and_bracket(stage, link6_prim):
    """M0609 본체는 유지하고 RG2 그리퍼 및 angle_bracket(+기존 realsense_d455)을 비활성화한다."""
    disabled = []
    hidden = []
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        name_lower = prim.GetName().lower()
        path_lower = str(prim.GetPath()).lower()
        if 'm0609' in name_lower:
            continue
        if 'allegro' in path_lower or path_lower.endswith('/rsd455') or '/rsd455/' in path_lower:
            continue
        if any(k in name_lower for k in RG2_AND_BRACKET_KEYWORDS):
            if not prim.IsInstanceProxy():
                if prim.IsActive():
                    prim.SetActive(False)
                    disabled.append(str(prim.GetPath()))
            else:
                img = UsdGeom.Imageable(prim)
                if img:
                    img.MakeInvisible()
                    hidden.append(str(prim.GetPath()))
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)

    link6_path = str(link6_prim.GetPath())
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if prim.IsA(UsdPhysics.FixedJoint):
            fj = UsdPhysics.FixedJoint(prim)
            b0 = [str(p) for p in fj.GetBody0Rel().GetTargets()]
            b1 = [str(p) for p in fj.GetBody1Rel().GetTargets()]
            if link6_path in b0 or link6_path in b1:
                joined = ' '.join(b0 + b1).lower()
                if 'allegro' not in joined:
                    if not prim.IsInstanceProxy() and prim.IsActive():
                        prim.SetActive(False)
                        disabled.append(str(prim.GetPath()))
    print(f'[Allegro 장착] RG2 + angle_bracket 비활성화 ({len(disabled)}개, 숨김 {len(hidden)}개)')


def _load_fresh_allegro(stage, default_parent_path: str):
    """defaultPrim(/ridgeback) 아래에 깨끗한 Allegro Hand 를 로드한다."""
    target_path = f'{default_parent_path}/allegro_hand'
    for prim in list(stage.Traverse()):
        if not prim.IsValid() or prim.IsA(UsdPhysics.Joint):
            continue
        if prim.GetName().lower().startswith('allegro'):
            stage.RemovePrim(str(prim.GetPath()))
    prim = stage.DefinePrim(target_path, 'Xform')
    prim.GetReferences().AddReference(ALLEGRO_USD_URL)
    print(f'[Allegro 장착] Allegro Hand 로드: {target_path}')
    return prim


def _find_allegro_root_body_and_joints(allegro_prim):
    """Allegro 의 최상위 RigidBody 와 손가락 관절들을 찾고, 중첩 Articulation 및 월드 root_joint 를 비활성화한다."""
    stage = allegro_prim.GetStage()
    joints = []
    palm_prim = None
    mount_prim = None
    for prim in Usd.PrimRange(allegro_prim, Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        if prim.GetName() == 'root_joint' and prim.IsA(UsdPhysics.FixedJoint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr().Set(False)
            if not prim.IsInstanceProxy():
                prim.SetActive(False)
        name = prim.GetName()
        if name == 'allegro_mount' and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            mount_prim = prim
        elif name == 'palm_link':
            palm_prim = prim
        if prim.IsA(UsdPhysics.RevoluteJoint):
            joints.append(prim)

    # allegro_mount 가 RigidBody 이고 root_joint 로 palm_link 와 이어져 있으면 mount 를, 아니면 palm_link 를 연결
    attach_body = mount_prim if mount_prim is not None else palm_prim
    if attach_body is None:
        raise RuntimeError(f'{allegro_prim.GetPath()} 에서 베이스 링크(allegro_mount/palm_link)를 찾지 못했습니다.')
    if palm_prim is None:
        palm_prim = attach_body
    return attach_body, palm_prim, joints


def _apply_valve_physics(stage, default_parent: str, allegro_prim, joints):
    """원형 밸브 파지/회전을 위해 높은 마찰력 재질과 손가락 구동 강성/초기 자세를 적용한다."""
    mat_scope = f'{default_parent}/Looks'
    if not stage.GetPrimAtPath(mat_scope):
        UsdGeom.Scope.Define(stage, mat_scope)
    mat_path = f'{mat_scope}/AllegroValveGrip'
    mat = UsdShade.Material.Define(stage, mat_path)
    pmat = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pmat.CreateStaticFrictionAttr().Set(1.2)
    pmat.CreateDynamicFrictionAttr().Set(1.0)
    pmat.CreateRestitutionAttr().Set(0.0)

    for prim in Usd.PrimRange(allegro_prim, Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                mat, UsdShade.Tokens.weakerThanDescendants, 'physics'
            )

    for jprim in joints:
        drive = UsdPhysics.DriveAPI.Get(jprim, 'angular')
        if not drive:
            drive = UsdPhysics.DriveAPI.Apply(jprim, 'angular')
        drive.CreateStiffnessAttr().Set(80.0)
        drive.CreateDampingAttr().Set(8.0)
        drive.CreateMaxForceAttr().Set(15.0)
        drive.CreateTargetPositionAttr().Set(0.0)
    print(f'[Allegro 장착] 물리 튜닝 완료 (관절 {len(joints)}개, 마찰계수 1.2/1.0)')


def _attach_rsd455_to_palm(stage, default_parent: str, palm_prim):
    """Allegro 손등(palm_link) 위에 RSD455 카메라를 배치하고 FixedJoint 로 결합한다."""
    rsd_path = f'{default_parent}/rsd455'
    if stage.GetPrimAtPath(rsd_path):
        stage.RemovePrim(rsd_path)
    if not os.path.exists(LOCAL_RSD455_USD):
        print(f'[Allegro 장착] 경고: 로컬 RSD455 에셋 없음 ({LOCAL_RSD455_USD})')
        return None

    rsd_prim = stage.DefinePrim(rsd_path, 'Xform')
    rsd_prim.GetReferences().AddReference('./robot/rsd455/rsd455.usd')

    # palm_link 기준: +X=손끝(위), +Z=손바닥(앞), -Z=손등(뒤).
    # 손등 바깥면(z=-0.055) 정중앙(x=+0.025)에 붙이고, 렌즈(+X)가 손끝(+X)과 앞(+Z) 사이를 보도록 Y축 -20도 회전
    palm_xf = UsdGeom.Xformable(palm_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    local_cam = Gf.Matrix4d(1.0)
    local_cam.SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), -20.0))
    local_cam.SetTranslateOnly(Gf.Vec3d(0.025, 0.0, -0.055))
    target_world = local_cam * palm_xf

    parent_prim = rsd_prim.GetParent()
    parent_xf = (
        UsdGeom.Xformable(parent_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        if parent_prim.IsValid() else Gf.Matrix4d(1.0)
    )
    UsdGeom.Xformable(rsd_prim).ClearXformOpOrder()
    UsdGeom.Xformable(rsd_prim).AddTransformOp().Set(target_world * parent_xf.GetInverse())

    # RSD455 내부 RigidBody 찾기
    cam_body = rsd_prim
    for p in Usd.PrimRange(rsd_prim, Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            cam_body = p
            break
    if not cam_body.HasAPI(UsdPhysics.RigidBodyAPI):
        UsdPhysics.RigidBodyAPI.Apply(cam_body)
        UsdPhysics.MassAPI.Apply(cam_body).CreateMassAttr(0.08)

    fj_path = f'{palm_prim.GetPath()}/FixedJoint_Allegro_RSD455'
    if stage.GetPrimAtPath(fj_path):
        stage.RemovePrim(fj_path)
    fj = UsdPhysics.FixedJoint.Define(stage, fj_path)
    fj.GetBody0Rel().SetTargets([palm_prim.GetPath()])
    fj.GetBody1Rel().SetTargets([cam_body.GetPath()])

    rel_in_palm = (
        UsdGeom.Xformable(cam_body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        * palm_xf.GetInverse()
    )
    pos0 = rel_in_palm.ExtractTranslation()
    rot0 = rel_in_palm.ExtractRotationQuat()
    im0 = rot0.GetImaginary()
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(pos0[0]), float(pos0[1]), float(pos0[2])))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(float(rot0.GetReal()), float(im0[0]), float(im0[1]), float(im0[2])))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    fj.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    # palm_link 와 카메라 간 자기충돌 비활성화
    UsdPhysics.FilteredPairsAPI.Apply(palm_prim).CreateFilteredPairsRel().AddTarget(cam_body.GetPath())
    print(f'[Allegro 장착] 손등 RSD455 장착 완료: {palm_prim.GetPath()} <-> {cam_body.GetPath()}')
    return cam_body


def fix_rsd455_joint():
    """현재 스테이지에 배치된 rsd455 위치·각도를 그대로 유지한 채 palm_link 고정 관절과 충돌 예외를 맞춘다."""
    import omni.timeline
    import omni.usd

    timeline = omni.timeline.get_timeline_interface()
    if timeline.is_playing():
        timeline.stop()

    stage = omni.usd.get_context().get_stage()
    palm_prim = stage.GetPrimAtPath('/ridgeback/allegro_hand/palm_link')
    rsd_prim = stage.GetPrimAtPath('/ridgeback/rsd455')
    if not palm_prim.IsValid() or not rsd_prim.IsValid():
        raise RuntimeError('palm_link 또는 /ridgeback/rsd455 를 찾지 못했습니다.')

    cam_body = rsd_prim
    for p in Usd.PrimRange(rsd_prim, Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            cam_body = p
            break
    if not cam_body.HasAPI(UsdPhysics.RigidBodyAPI):
        UsdPhysics.RigidBodyAPI.Apply(cam_body)
        UsdPhysics.MassAPI.Apply(cam_body).CreateMassAttr(0.08)

    palm_xf = UsdGeom.Xformable(palm_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    cam_xf = UsdGeom.Xformable(cam_body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    rel_in_palm = cam_xf * palm_xf.GetInverse()
    pos0 = rel_in_palm.ExtractTranslation()
    rot0 = rel_in_palm.ExtractRotationQuat()
    im0 = rot0.GetImaginary()

    fj_path = f'{palm_prim.GetPath()}/FixedJoint_Allegro_RSD455'
    if stage.GetPrimAtPath(fj_path):
        stage.RemovePrim(fj_path)
    fj = UsdPhysics.FixedJoint.Define(stage, fj_path)
    fj.GetBody0Rel().SetTargets([palm_prim.GetPath()])
    fj.GetBody1Rel().SetTargets([cam_body.GetPath()])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(pos0[0]), float(pos0[1]), float(pos0[2])))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(float(rot0.GetReal()), float(im0[0]), float(im0[1]), float(im0[2])))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    fj.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    # 손등/손가락/손목과 RSD455 간 자기충돌 비활성화
    pairs = UsdPhysics.FilteredPairsAPI.Apply(cam_body).CreateFilteredPairsRel()
    for p in Usd.PrimRange(stage.GetPrimAtPath('/ridgeback/allegro_hand'), Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            pairs.AddTarget(p.GetPath())
    link6 = stage.GetPrimAtPath('/ridgeback/m0609_rg2_d455/link_6')
    if link6.IsValid():
        pairs.AddTarget(link6.GetPath())

    print(f'[RSD455 고정] 현재 위치로 픽스 완료: pos0={tuple(round(float(v), 4) for v in pos0)}')


def attach(z_offset_m: float = 0.005):
    import sys
    import omni.timeline
    import omni.usd

    if 'clean_floor_demo' in sys.modules:
        demo = getattr(sys.modules['clean_floor_demo'], '_ACTIVE_DEMO', None)
        if demo is not None:
            demo.stop()

    timeline = omni.timeline.get_timeline_interface()
    if timeline.is_playing():
        timeline.stop()

    stage = omni.usd.get_context().get_stage()
    link6_prim = _find_m0609_link6(stage)
    _disable_rg2_and_bracket(stage, link6_prim)

    default_prim = stage.GetDefaultPrim()
    default_parent = str(default_prim.GetPath()) if default_prim.IsValid() else '/World'
    allegro_prim = _load_fresh_allegro(stage, default_parent)
    attach_body, palm_prim, joints = _find_allegro_root_body_and_joints(allegro_prim)

    # link_6 끝단에 allegro_hand 배치 (z_offset_m 만큼 앞쪽)
    link6_xf = UsdGeom.Xformable(link6_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    offset_xf = Gf.Matrix4d(1.0)
    offset_xf.SetTranslateOnly(Gf.Vec3d(0.0, 0.0, z_offset_m))
    target_world_xf = offset_xf * link6_xf
    parent_prim = allegro_prim.GetParent()
    parent_xf = (
        UsdGeom.Xformable(parent_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        if parent_prim.IsValid() else Gf.Matrix4d(1.0)
    )
    UsdGeom.Xformable(allegro_prim).ClearXformOpOrder()
    UsdGeom.Xformable(allegro_prim).AddTransformOp().Set(target_world_xf * parent_xf.GetInverse())

    # attach_body(allegro_mount 또는 palm_link) 기준의 정확한 link_6 상대 변환 계산
    body_world_xf = UsdGeom.Xformable(attach_body).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    rel_in_link6 = body_world_xf * link6_xf.GetInverse()
    pos0 = rel_in_link6.ExtractTranslation()
    rot0 = rel_in_link6.ExtractRotationQuat()
    im0 = rot0.GetImaginary()

    fj_path = f'{link6_prim.GetPath()}/FixedJoint_M0609_Allegro'
    if stage.GetPrimAtPath(fj_path):
        stage.RemovePrim(fj_path)
    fj = UsdPhysics.FixedJoint.Define(stage, fj_path)
    fj.GetBody0Rel().SetTargets([link6_prim.GetPath()])
    fj.GetBody1Rel().SetTargets([attach_body.GetPath()])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(pos0[0]), float(pos0[1]), float(pos0[2])))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(float(rot0.GetReal()), float(im0[0]), float(im0[1]), float(im0[2])))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    fj.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))

    # link_6 과 Allegro 베이스 간 자기충돌 비활성화
    pairs = UsdPhysics.FilteredPairsAPI.Apply(link6_prim).CreateFilteredPairsRel()
    pairs.AddTarget(attach_body.GetPath())
    if palm_prim != attach_body:
        pairs.AddTarget(palm_prim.GetPath())

    _apply_valve_physics(stage, default_parent, allegro_prim, joints)
    _attach_rsd455_to_palm(stage, default_parent, palm_prim)
    print(f'[Allegro 장착] 완료: {link6_prim.GetPath()} <-> {attach_body.GetPath()}')
