"""
로봇 관절 찾기·읽기 (Isaac Sim 5.x, UsdPhysics). main_robot.usd(Ridgeback + M0609 + RG2), 지게차 등 공통.

관절 값은 USD 에 적힌 그대로 읽는다: localPos/Rot 는 각 body 프레임 기준, 각도 한계는 도(deg).
"""
from typing import Iterable, Optional

from .usd_utils import gf_quat_to_wxyz, iter_descendants, vec_to_tuple


def find_joints(root_prim, names: Optional[Iterable[str]] = None, schema=None) -> dict:
    """
    root_prim 아래 관절을 이름으로 모은다 → {이름: prim}.

    names: 찾을 관절 이름들 (None 이면 전부), schema: UsdPhysics.RevoluteJoint 등 (None 이면 모든 관절)
    같은 이름이 둘이면 먼저 나온 것을 쓴다 (로봇이 두 대면 root 를 로봇별로 넘긴다).
    """
    from pxr import UsdPhysics
    wanted = set(names) if names is not None else None
    kind = schema or UsdPhysics.Joint
    found = {}
    for prim in iter_descendants(root_prim):
        name = prim.GetName()
        if prim.IsA(kind) and (wanted is None or name in wanted) and name not in found:
            found[name] = prim
    return found


def require_joints(root_prim, names: Iterable[str], schema=None) -> dict:
    """find_joints 와 같지만 하나라도 없으면 RuntimeError (빠진 관절로 조용히 움직이지 않게)."""
    names = list(names)
    found = find_joints(root_prim, names, schema)
    missing = [n for n in names if n not in found]
    if missing:
        raise RuntimeError(f'{root_prim.GetPath()} 아래에서 관절을 찾지 못했습니다: {missing}')
    return found


def joint_bodies(joint_prim) -> tuple:
    """관절이 잇는 두 강체 경로 (body0, body1). 없으면 None."""
    from pxr import UsdPhysics
    joint = UsdPhysics.Joint(joint_prim)
    body0, body1 = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
    return (str(body0[0]) if body0 else None, str(body1[0]) if body1 else None)


def joint_frames(joint_prim) -> dict:
    """
    관절의 두 body 프레임 값.

    반환: {'pos0', 'rot0_wxyz', 'pos1', 'rot1_wxyz', 'body0', 'body1'}
    """
    from pxr import UsdPhysics
    joint = UsdPhysics.Joint(joint_prim)
    body0, body1 = joint_bodies(joint_prim)
    return {
        'pos0': vec_to_tuple(joint.GetLocalPos0Attr().Get()),
        'rot0_wxyz': gf_quat_to_wxyz(joint.GetLocalRot0Attr().Get()),
        'pos1': vec_to_tuple(joint.GetLocalPos1Attr().Get()),
        'rot1_wxyz': gf_quat_to_wxyz(joint.GetLocalRot1Attr().Get()),
        'body0': body0,
        'body1': body1,
    }


def revolute_joint_info(joint_prim) -> dict:
    """회전 관절 값: joint_frames + {'axis': 'X'|'Y'|'Z', 'lower_deg', 'upper_deg'}."""
    from pxr import UsdPhysics
    joint = UsdPhysics.RevoluteJoint(joint_prim)
    info = joint_frames(joint_prim)
    info.update(axis=str(joint.GetAxisAttr().Get()),
                lower_deg=float(joint.GetLowerLimitAttr().Get()),
                upper_deg=float(joint.GetUpperLimitAttr().Get()))
    return info


def find_fixed_joint_to(root_prim, body1_path: str):
    """body1 이 body1_path 인 고정 관절 (예: 베이스 → 팔 base_link 장착). 없으면 None."""
    from pxr import UsdPhysics
    for prim in iter_descendants(root_prim):
        if prim.IsA(UsdPhysics.FixedJoint) and joint_bodies(prim)[1] == body1_path:
            return prim
    return None


def rigid_body_paths(root_prim, names: Iterable[str]) -> dict:
    """이름이 names 에 있는 강체 prim 경로 {이름: 경로} (충돌 제외 대상 모을 때)."""
    from pxr import UsdPhysics
    wanted = set(names)
    return {p.GetName(): str(p.GetPath()) for p in iter_descendants(root_prim)
            if p.GetName() in wanted and p.HasAPI(UsdPhysics.RigidBodyAPI)}


def read_joint_position_deg(joint_prim) -> Optional[float]:
    """
    시뮬레이션 중 회전 관절의 현재 각도 (deg). PhysX 가 관절 상태를 USD 에 써 줄 때만 값이 있다.

    값이 없으면 None (그때는 Articulation API 로 읽는다). 개루프 제어의 도달 확인용.
    """
    attr = joint_prim.GetAttribute('state:angular:physics:position')
    if not attr or not attr.HasAuthoredValue():
        return None
    return float(attr.Get())
