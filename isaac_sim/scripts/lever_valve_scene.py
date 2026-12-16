"""A/B 검토 씬에 레버 밸브를 배치하고 PhysX 회전을 관측한다."""

from math import atan2, degrees, isfinite
from pathlib import Path

from .swing_pipe_motion import SWING_FILL_ROOTS

_ASSET = (Path(__file__).resolve().parents[1] / 'assets/solvent_facility/assets/'
          'valves/lever_valve.usda')
_OPEN_ANGLE_DEG = 90.0
_OPEN_TOLERANCE_DEG = 2.0
_SIDE_MOUNT_ROLL_DEG = -90.0
_CLOSED_HANDLE_OFFSET_DEG = 90.0


def _lever_angle_deg(fixed, handle) -> float | None:
    """두 PhysX 강체의 xyzw 회전에서 고정 몸체 기준 Z축 각도를 얻는다."""
    x0, y0, z0, w0 = map(float, fixed)
    x1, y1, z1, w1 = map(float, handle)
    w = x0 * x1 + y0 * y1 + z0 * z1 + w0 * w1
    z = w0 * z1 - z0 * w1 - x0 * y1 + y0 * x1
    if not isfinite(w) or not isfinite(z) or (w == 0.0 and z == 0.0):
        return None
    return (degrees(2.0 * atan2(z, w)) + 180.0) % 360.0 - 180.0


def _is_open_angle(angle: float | None) -> bool | None:
    if angle is None:
        return None
    joint_angle = (angle - _CLOSED_HANDLE_OFFSET_DEG + 180.0) % 360.0 - 180.0
    return abs(joint_angle - _OPEN_ANGLE_DEG) <= _OPEN_TOLERANCE_DEG


class LeverValves:
    """검토 씬의 임시 밸브 외형을 세션 레이어에서 물리 레버로 교체한다."""

    def __init__(self, stage) -> None:
        from pxr import Gf, Usd, UsdGeom, UsdPhysics

        self.paths = {key: f'{root}/RuntimeLeverValve' for key, root in SWING_FILL_ROOTS.items()}
        mounts = {}
        for path in self.paths.values():
            parent = path.rsplit('/', 1)[0]
            old_body = stage.GetPrimAtPath(f'{parent}/ValveBody')
            old_handle = stage.GetPrimAtPath(f'{parent}/ValveHandle')
            if not old_body or not old_handle or stage.GetPrimAtPath(path):
                raise ValueError(f'레버 밸브를 설치할 검토 씬 위치가 없습니다. {parent}')
            mount = stage.GetPrimAtPath(f'{parent}/ValveMount')
            if not mount:
                raise ValueError(f'밸브 장착 위치(ValveMount)를 찾지 못했습니다. {parent}')
            mounts[path] = (old_body, old_handle, mount)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for path, (old_body, old_handle, mount) in mounts.items():
                valve = UsdGeom.Xform.Define(stage, path)
                if not valve.GetPrim().GetReferences().AddReference(str(_ASSET)):
                    raise RuntimeError(f'밸브 에셋 참조 실패. {path}')
                # 위치·방향·크기는 씬의 ValveMount가 정한다. A/B는 통로를 사이에 두고 서로 마주 보도록
                # 씬에서 A의 ValveMount만 180도 돌려 둔다. 밸브는 고정 배관 중심선 위에 끼워진다.
                mount_local = UsdGeom.Xformable(mount).GetLocalTransformation(
                    Usd.TimeCode.Default())
                valve.AddTransformOp().Set(Gf.Matrix4d(mount_local))
                valve.AddRotateXOp().Set(_SIDE_MOUNT_ROLL_DEG)
                handle = UsdGeom.Xformable(stage.GetPrimAtPath(f'{path}/Handle'))
                handle.AddRotateZOp().Set(_CLOSED_HANDLE_OFFSET_DEG)
                joint = UsdPhysics.RevoluteJoint.Get(stage, f'{path}/Rotate')
                closed_rot = Gf.Rotation(
                    Gf.Vec3d(0.0, 0.0, 1.0), _CLOSED_HANDLE_OFFSET_DEG).GetQuat()
                joint.CreateLocalRot0Attr().Set(Gf.Quatf(
                    closed_rot.GetReal(), Gf.Vec3f(*closed_rot.GetImaginary()),
                ))
                old_body.SetActive(False)
                old_handle.SetActive(False)
        self._simulation = None
        self._views = {}

    def is_open(self, station_id: str) -> bool | None:
        """라이브 PhysX 강체의 레버 회전으로 작업장별 열림을 판단한다."""
        import omni.physics.tensors as tensors

        path = self.paths[station_id]
        try:
            if self._simulation is None:
                self._simulation = tensors.create_simulation_view('numpy')
                self._simulation.set_subspace_roots('/')
            if station_id not in self._views:
                bodies = tuple(self._simulation.create_rigid_body_view(f'{path}/{name}')
                               for name in ('FixedBody', 'Handle'))
                if any(body is None or body.count != 1 for body in bodies):
                    return None
                self._views[station_id] = bodies
            fixed, handle = (body.get_transforms()[0][3:7] for body in self._views[station_id])
        except RuntimeError:
            self._simulation = None
            self._views.clear()
            return None
        return _is_open_angle(_lever_angle_deg(fixed, handle))
