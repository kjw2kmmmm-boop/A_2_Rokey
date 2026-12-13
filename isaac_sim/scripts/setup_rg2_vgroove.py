"""
main_robot.usd 에서 Allegro Hand 를 제거하고 원래 RG2 그리퍼 + D455 카메라를 복구한 뒤,
양쪽 손가락(left_inner_finger, right_inner_finger) 안쪽 면에 폭 20 mm V홈 고무 패드를 장착하는 스크립트.
"""
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade


def restore_rg2_and_add_vgroove():
    import omni.timeline
    import omni.usd

    tl = omni.timeline.get_timeline_interface()
    if tl.is_playing():
        tl.stop()

    stage = omni.usd.get_context().get_stage()

    # 1) Allegro Hand 및 수동 RSD455/조인트 제거
    for path in (
        '/ridgeback/allegro_hand',
        '/ridgeback/rsd455',
        '/ridgeback/m0609_rg2_d455/link_6/FixedJoint_M0609_Allegro',
    ):
        if stage.GetPrimAtPath(path):
            stage.RemovePrim(path)

    # 2) 비활성화된 RG2 + angle_bracket(RSD455 포함) 복구 (단, m0609_rg2_d455/root_joint 는 제외)
    arm_root = stage.GetPrimAtPath('/ridgeback/m0609_rg2_d455')
    pred = Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)
    restored = 0
    for p in Usd.PrimRange(arm_root, pred):
        if p.GetName() == 'root_joint':
            continue
        if not p.IsInstanceProxy() and not p.IsActive():
            p.SetActive(True)
            restored += 1

    # 3) RG2 finger_joint 구동 강성/힘 보정 (최대 40 N, V홈 파지용)
    fj = stage.GetPrimAtPath('/ridgeback/m0609_rg2_d455/joints/finger_joint')
    if fj.IsValid():
        drive = UsdPhysics.DriveAPI.Get(fj, 'angular') or UsdPhysics.DriveAPI.Apply(fj, 'angular')
        drive.CreateStiffnessAttr().Set(40.0)
        drive.CreateDampingAttr().Set(4.0)
        drive.CreateMaxForceAttr().Set(40.0)

    # 4) V홈 고무 패드 재질 (고마찰 mu_s=0.85, mu_d=0.75)
    mat_path = '/ridgeback/Looks/RG2_VGrooveRubber'
    mat = UsdShade.Material.Define(stage, mat_path)
    pmat = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pmat.CreateStaticFrictionAttr().Set(0.85)
    pmat.CreateDynamicFrictionAttr().Set(0.75)
    pmat.CreateRestitutionAttr().Set(0.0)

    # 5) left_inner_finger / right_inner_finger 안쪽 면에 폭 20 mm V홈 패드 장착
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    l_prim = stage.GetPrimAtPath('/ridgeback/m0609_rg2_d455/left_inner_finger')
    r_prim = stage.GetPrimAtPath('/ridgeback/m0609_rg2_d455/right_inner_finger')
    l_pos = UsdGeom.Xformable(l_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    r_pos = UsdGeom.Xformable(r_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
    inward_world = Gf.Vec3d(r_pos - l_pos)
    inward_world.Normalize()

    for idx, (f_prim, sign) in enumerate(((l_prim, 1.0), (r_prim, -1.0))):
        f_xf = UsdGeom.Xformable(f_prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        f_bb = cache.ComputeWorldBound(f_prim).ComputeAlignedBox()
        center_w = (f_bb.GetMin() + f_bb.GetMax()) * 0.5
        # 손가락 안쪽 면 방향으로 약간 돌출된 V홈 2개 날개 (상하 45° 경사)
        inward_dir = inward_world * sign
        inward_local = f_xf.GetInverse().TransformDir(inward_dir)
        inward_local.Normalize()
        center_local = f_xf.GetInverse().Transform(center_w)

        pad_root = f'{f_prim.GetPath()}/VGroovePad'
        if stage.GetPrimAtPath(pad_root):
            stage.RemovePrim(pad_root)
        pad_xf = UsdGeom.Xform.Define(stage, pad_root)
        UsdGeom.XformCommonAPI(pad_xf).SetTranslate(
            Gf.Vec3d(*(center_local + inward_local * 0.008))
        )

        # V홈 상단/하단 2개 쐐기 날개 (폭 20 mm = 0.020 m, 45° 경사)
        for wing_name, z_off, tilt_deg in (('WingTop', 0.006, 35.0), ('WingBot', -0.006, -35.0)):
            w_path = f'{pad_root}/{wing_name}'
            cube = UsdGeom.Cube.Define(stage, w_path)
            cube.CreateSizeAttr(1.0)
            cube.CreateDisplayColorAttr([Gf.Vec3f(0.12, 0.12, 0.14)])
            api = UsdGeom.XformCommonAPI(cube)
            api.SetTranslate(Gf.Vec3d(0.0, 0.0, z_off))
            api.SetRotate(Gf.Vec3f(tilt_deg, 0.0, 0.0))
            api.SetScale(Gf.Vec3f(0.020, 0.012, 0.004))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
                mat, UsdShade.Tokens.weakerThanDescendants, 'physics'
            )

        # 기존 핑거 충돌에도 고마찰 재질 바인딩
        UsdShade.MaterialBindingAPI.Apply(f_prim).Bind(
            mat, UsdShade.Tokens.weakerThanDescendants, 'physics'
        )

    print(f'[RG2+V홈] 복구 완료 (활성화 {restored}개, V홈 패드 20 mm 장착, mu=0.85/0.75)')
