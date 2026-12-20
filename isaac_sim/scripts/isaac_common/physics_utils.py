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


def plan_fixed_mass(root_mass_kg, child_masses_kg, total_kg):
    """
    고정 질량 배분 계획 (순수 함수, Isaac 없이 테스트 가능).

    기존 질량 합이 0보다 크면 루트·자식 비율을 그대로 두고 전체만 total_kg로 맞춘다
    (무게중심 분포가 덜 흔들린다). 기존 합이 0이면(값이 없거나 전부 0) 전부 루트에 둔다.
    반환: (new_root_kg, [new_child_kg, ...]) — 단위 kg.
    """
    child_masses = [float(v) for v in child_masses_kg]
    total = float(total_kg)
    root_old = float(root_mass_kg)
    if not math.isfinite(total) or total <= 0:
        raise ValueError('고정 질량은 양의 유한한 값이어야 합니다.')
    if not math.isfinite(root_old) or root_old < 0 or any(
            not math.isfinite(v) or v < 0 for v in child_masses):
        raise ValueError('기존 질량은 0 이상의 유한한 값이어야 합니다.')
    old_total = root_old + sum(child_masses)
    if old_total <= 0:
        return total, [0.0] * len(child_masses)
    scale = total / old_total
    return root_old * scale, [v * scale for v in child_masses]


def ibc_root_candidates(paths, base_path='/World/IBC'):
    """
    prim 경로 목록에서 IBC 탱크 루트 후보만 거른다 (순수 함수).

    창고 씬 구조: /World/IBC/Storage/North_1..., /World/IBC/Filling/North_4(A)처럼
    Storage·Filling 아래 탱크 이름으로 끝나는 prim. 단일 탱크 에셋의 /World/IBC/Base도 포함.
    """
    import re

    base = str(base_path).rstrip('/')
    pattern = re.compile(r'^' + re.escape(base) + r'/(?:Storage|Filling)/(?:North|South)_\d+$')
    found = {p for p in paths if pattern.match(str(p)) or str(p) == base + '/Base'}
    return sorted(found)


def _has_api(prim, api_cls) -> bool:
    try:
        return bool(prim.HasAPI(api_cls))
    except Exception:
        return bool(api_cls(prim))


def read_rigid_mass_kg(stage, root_path):
    """
    루트와 자식 전 prim의 physics:mass를 더한 값과 개수를 돌려준다 (Isaac 필요).

    값 없는 prim은 0으로 치고 with_mass_count에 세지 않는다.
    반환 dict: total_kg(전 prim 합), rigid_total_kg(강체만 합), prim_count(검사한 prim 수),
    with_mass_count, rigid_count, per_prim[{path, mass_kg|None, rigid, time_samples}].
    mass는 시간 샘플이 있으면 그때 읽은 값이라, 채움 연동 에셋에서는 시각에 따라 달라질 수 있다.
    """
    from pxr import Usd, UsdPhysics

    root = stage.GetPrimAtPath(str(root_path))
    if not root or not root.IsValid():
        raise RuntimeError(f'prim 없음: {root_path}')
    per_prim = []
    for prim in Usd.PrimRange(root):
        attr = prim.GetAttribute('physics:mass')
        value = None
        time_samples = 0
        if attr:
            try:
                time_samples = int(attr.GetNumTimeSamples())
            except Exception:
                time_samples = 0
            raw = attr.Get()
            value = None if raw is None else float(raw)
        per_prim.append({
            'path': str(prim.GetPath()),
            'mass_kg': value,
            'rigid': _has_api(prim, UsdPhysics.RigidBodyAPI),
            'time_samples': time_samples,
        })
    rigid = [p for p in per_prim if p['rigid']]
    total = sum(p['mass_kg'] or 0.0 for p in per_prim)
    return {
        'root_path': str(root_path),
        'total_kg': float(total),
        'rigid_total_kg': float(sum(p['mass_kg'] or 0.0 for p in rigid)),
        'prim_count': len(per_prim),
        'with_mass_count': sum(1 for p in per_prim if p['mass_kg'] is not None),
        'rigid_count': len(rigid),
        'per_prim': per_prim,
    }


def _set_mass_runtime(stage, prim, mass_kg, warnings):
    """세션 레이어에서만 질량을 쓴다 (에셋 파일은 건드리지 않는다). 시간 샘플은 지워 고정 중 무시되게 한다."""
    from pxr import Usd, UsdPhysics

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if not _has_api(prim, UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI.Apply(prim)
        mass_api = UsdPhysics.MassAPI.Apply(prim)
        attr = mass_api.GetMassAttr() or mass_api.CreateMassAttr(float(mass_kg))
        try:
            for time_code in attr.GetTimeSamples():
                attr.Clear(Usd.TimeCode(float(time_code)))
        except Exception as error:
            warnings.append(f'{prim.GetPath()}: 시간 샘플 지우기 실패 ({error})')
        attr.Set(float(mass_kg))


def apply_fixed_mass_kg(stage, root_path, mass_kg):
    """
    루트 아래 전체 질량 합을 mass_kg로 고정한다 (실행 중 stage만, 파일 저장 안 함).

    강체가 루트 하나뿐이면 루트 질량만 mass_kg로 둔다. 강체가 여럿이면 plan_fixed_mass로
    기존 비율대로 나눠 합이 mass_kg가 되게 한다. 채움 질량의 시간 샘플(ibc_fill의
    60→1032 kg 같은 것)이 있으면 세션 레이어에서 지워 고정 중에는 무시되게 한다.
    반환: 바꾸기 전 read_rigid_mass_kg 결과에 적용 계획과 뒤 값을 붙인 dict.
    """
    total = float(mass_kg)
    if not math.isfinite(total) or total <= 0:
        raise ValueError('고정 질량은 양의 유한한 값이어야 합니다.')
    root = stage.GetPrimAtPath(str(root_path))
    if not root or not root.IsValid():
        raise RuntimeError(f'prim 없음: {root_path}')
    previous = read_rigid_mass_kg(stage, root_path)
    rigid_entries = [p for p in previous['per_prim'] if p['rigid']]
    warnings = []
    if any(p['time_samples'] for p in previous['per_prim']):
        warnings.append('시간 샘플이 있는 mass를 찾음: 세션 레이어에서 지우고 고정값만 남긴다')

    def mass_of(entry):
        return float(entry['mass_kg'] or 0.0)

    root_entry = next((p for p in rigid_entries if p['path'] == str(root_path)), None)
    prim_by_path = {p['path']: stage.GetPrimAtPath(p['path']) for p in rigid_entries}
    if not rigid_entries:
        plan_root, plan_children = total, []
        _set_mass_runtime(stage, root, plan_root, warnings)
    elif root_entry is not None:
        child_entries = [p for p in rigid_entries if p is not root_entry]
        plan_root, plan_children = plan_fixed_mass(
            mass_of(root_entry), [mass_of(p) for p in child_entries], total)
        _set_mass_runtime(stage, root, plan_root, warnings)
        for entry, planned in zip(child_entries, plan_children):
            _set_mass_runtime(stage, prim_by_path[entry['path']], planned, warnings)
    else:
        # 루트는 강체가 아니고 자식만 강체: 자식들 합만 total로 맞추고 루트는 건드리지 않는다.
        plan_root, plan_children = plan_fixed_mass(
            0.0, [mass_of(p) for p in rigid_entries], total)
        for entry, planned in zip(rigid_entries, plan_children):
            _set_mass_runtime(stage, prim_by_path[entry['path']], planned, warnings)
        plan_root = None  # 루트는 강체가 아니라 적용하지 않았으므로 기록용으로는 없음
    after = read_rigid_mass_kg(stage, root_path)
    previous.update({
        'applied_mass_kg': total,
        'plan_root_kg': plan_root,
        'plan_child_kg': plan_children,
        'warnings': warnings,
        'after': after,
    })
    return previous


def find_ibc_root_paths(stage, base_path='/World/IBC'):
    """베이스 아래 탱크 루트 경로들을 찾는다 (경로 판정은 ibc_root_candidates 순수 함수)."""
    from pxr import Usd

    base = stage.GetPrimAtPath(str(base_path))
    if not base or not base.IsValid():
        return []
    return ibc_root_candidates([str(p.GetPath()) for p in Usd.PrimRange(base)], base_path)
