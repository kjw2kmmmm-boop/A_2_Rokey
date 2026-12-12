"""A/B 검토 씬에 레버 밸브를 배치하고 PhysX 회전을 관측한다."""

from math import atan2, degrees, isfinite
from pathlib import Path

_SWING_ROOT = '/World/SwingFill'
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

        self.paths = {key: f'{_SWING_ROOT}/{side}/RuntimeLeverValve'
                      for key, side in (('A', 'North'), ('B', 'South'))}
        mounts = {}
        for path in self.paths.values():
            parent = path.rsplit('/', 1)[0]
            old_body = stage.GetPrimAtPath(f'{parent}/ValveBody')
            old_handle = stage.GetPrimAtPath(f'{parent}/ValveHandle')
            if not old_body or not old_handle or stage.GetPrimAtPath(path):
                raise ValueError(f'레버 밸브를 설치할 검토 씬 위치가 없습니다. {parent}')
            run = stage.GetPrimAtPath(f'{parent}/FixedRun')
            if not run:
                raise ValueError(f'옆에 배치할 고정 배관을 찾지 못했습니다. {parent}')
            mounts[path] = (old_body, old_handle, run)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            for path, (old_body, old_handle, run) in mounts.items():
                valve = UsdGeom.Xform.Define(stage, path)
                if not valve.GetPrim().GetReferences().AddReference(str(_ASSET)):
                    raise RuntimeError(f'밸브 에셋 참조 실패. {path}')
                center = old_body.GetAttribute('xformOp:translate').Get()
                flange = stage.GetPrimAtPath(f'{path}/FixedBody/Inlet/Flange')
                offset_m = run.GetAttribute('radius').Get() + flange.GetAttribute('radius').Get()
                # North/South 부모의 반대 yaw 때문에 로컬 +Y가 양쪽 모두 통로 쪽이다.
                valve.AddTranslateOp().Set(Gf.Vec3d(center[0], center[1] + offset_m, center[2]))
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
