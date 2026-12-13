"""물리 설정 헬퍼 (Isaac Sim 5.x, UsdPhysics). 충돌·강체·재질·고정 관절·관절 드라이브."""
import math
from typing import Iterable, Optional

import numpy as np

from .transform_utils import rot_to_quat_wxyz


def add_collision(prim) -> None:
    """도형 prim 에 충돌을 켠다 (Cube/Cylinder/Sphere 는 모양 그대로 충돌, 메시는 기본 근사)."""
    from pxr import UsdPhysics
    UsdPhysics.CollisionAPI.Apply(prim)


def make_rigid_body(prim, mass_kg: Optional[float] = None) -> None:
    """
    Prim(보통 Xform)을 강체로 만든다. 자식 도형의 충돌이 이 강체 하나로 묶인다.

    mass_kg 를 안 주면 충돌 모양과 밀도로 PhysX 가 계산한다.
    """
    from pxr import UsdPhysics
    UsdPhysics.RigidBodyAPI.Apply(prim)
    if mass_kg is not None:
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass_kg))


def make_physics_material(stage, path: str, static_friction: float = 0.6,
                          dynamic_friction: float = 0.5, restitution: float = 0.0):
    """마찰·반발 물리 재질을 만든다. bind_physics_material 로 붙인다."""
    from pxr import UsdPhysics, UsdShade
    material = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(float(static_friction))
    api.CreateDynamicFrictionAttr(float(dynamic_friction))
    api.CreateRestitutionAttr(float(restitution))
    return material


def bind_physics_material(prim, material) -> None:
    """물리 재질을 prim (과 자식 충돌) 에 붙인다. 보이는 재질과 따로 'physics' 용도로 붙는다."""
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        material, UsdShade.Tokens.weakerThanDescendants, 'physics')


def filter_collisions(prim, other_paths: Iterable[str]) -> int:
    """
    Prim 과 other_paths 강체들 사이 충돌을 끈다 (예: 그리퍼와 잡은 물체가 서로 튕기지 않게).

    반환: 추가한 대상 수
    """
    from pxr import UsdPhysics
    rel = UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel()
    count = 0
    for path in other_paths:
        rel.AddTarget(path)
        count += 1
    return count


def create_fixed_joint(stage, path: str, body0_path: str, body1_path: str,
                       body1_in_body0: np.ndarray):
    """
    body0 과 body1 을 지금 상대 자세 그대로 고정한다 (잡기, 툴 장착). 이미 있으면 덮어쓰고 켠다.

    body1_in_body0: body0 프레임에서 본 body1 의 자세 (numpy 4x4)
                    = inv(world_transform(body0)) @ world_transform(body1)
    articulation 밖 관절로 만든다 (로봇 관절 트리에 끼어들지 않게).
    """
    from pxr import Gf, UsdPhysics
    w, x, y, z = rot_to_quat_wxyz(body1_in_body0[:3, :3])
    joint = UsdPhysics.FixedJoint.Define(stage, path)
    joint.CreateBody0Rel().SetTargets([body0_path])
    joint.CreateBody1Rel().SetTargets([body1_path])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in body1_in_body0[:3, 3]]))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(float(w), Gf.Vec3f(float(x), float(y), float(z))))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))
    joint.CreateExcludeFromArticulationAttr().Set(True)
    joint.CreateJointEnabledAttr().Set(True)
    return joint


def set_joint_enabled(stage, path: str, enabled: bool) -> bool:
    """관절을 켜거나 끈다 (놓기). 관절이 없으면 False."""
    from pxr import UsdPhysics
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return False
    UsdPhysics.Joint(prim).GetJointEnabledAttr().Set(bool(enabled))
    return True


def set_revolute_target_rad(joint_prim, angle_rad: float) -> None:
    """
    회전 관절 드라이브의 목표 각도를 바꾼다 (USD 는 도 단위라 여기서 바꿔 넣는다).

    관절에 angular DriveAPI 가 있어야 한다 (로봇 에셋에 보통 있음). 개루프: 실제 도달 여부는 따로 확인.
    """
    from pxr import UsdPhysics
    UsdPhysics.DriveAPI(joint_prim, 'angular').GetTargetPositionAttr().Set(math.degrees(float(angle_rad)))


def set_revolute_target_deg(joint_prim, angle_deg: float) -> None:
    """회전 관절 드라이브 목표를 도 단위로 바로 넣는다 (그리퍼 손가락처럼 도로 정한 값)."""
    from pxr import UsdPhysics
    UsdPhysics.DriveAPI(joint_prim, 'angular').GetTargetPositionAttr().Set(float(angle_deg))
