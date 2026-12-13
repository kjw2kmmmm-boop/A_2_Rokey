"""안착이 확인된 IBC에 창고 씬의 런타임 커플러 관절을 연결한다."""

from collections.abc import Mapping

from .scene_pipe_observation import PipeJointBinding

_STATION_ROOT = '/World/IBC/Filling'
_STORAGE_ROOT = '/World/IBC/Storage'
_JOINT_NAME = 'RuntimeCouplerJoint'


class RuntimeCouplers:
    """A/B별 고정 관절을 USD 세션 레이어에 생성한다."""

    def __init__(self, stage, pipe_bodies: Mapping[str, str], *,
                 tank_paths: tuple[str, ...] | None = None) -> None:
        self._stage = stage
        stations = {prim.GetAttribute('station:id').Get(): str(prim.GetPath())
                    for prim in stage.GetPrimAtPath(_STATION_ROOT).GetChildren()}
        if set(stations) != {'A', 'B'} or set(pipe_bodies) != set(stations):
            raise ValueError('씬 작업장과 배관 본체는 A/B 각각 하나씩 필요합니다.')
        if len(set(pipe_bodies.values())) != 2:
            raise ValueError('A/B에는 각자 다른 배관 본체가 필요합니다.')
        self._bindings = {key: PipeJointBinding(f'{path}/{_JOINT_NAME}', pipe_bodies[key])
                          for key, path in stations.items()}
        if tank_paths is None:
            tank_paths = tuple(str(prim.GetPath()) for prim in
                               stage.GetPrimAtPath(_STORAGE_ROOT).GetChildren())
        self.tank_paths = tank_paths

    @property
    def bindings(self) -> dict[str, PipeJointBinding]:
        """씬 브리지가 관측할 A/B 커플러 경로를 반환한다."""
        return self._bindings.copy()

    def connect(self, station_id: str, tank_body_path: str, mating_point_path: str,
                *, seat_confirmed: bool, time_code: float | None = None,
                world_frames: tuple | None = None) -> None:
        """안착 판정 이후 현재 자세를 유지하는 비파단 고정 관절을 생성한다."""
        if seat_confirmed is not True:
            raise ValueError('안착이 확인된 뒤에만 커플러를 연결할 수 있습니다.')
        if station_id not in self._bindings:
            raise ValueError('작업장은 A 또는 B여야 합니다.')
        tanks = [path for path in self.tank_paths
                 if tank_body_path == path or tank_body_path.startswith(path + '/')]
        if len(tanks) != 1:
            raise ValueError('등록된 IBC의 강체 경로가 필요합니다.')

        from pxr import Gf, Usd, UsdGeom, UsdPhysics

        binding = self._bindings[station_id]
        stage = self._stage
        pipe = stage.GetPrimAtPath(binding.pipe_body_path)
        tank = stage.GetPrimAtPath(tank_body_path)
        mating = stage.GetPrimAtPath(mating_point_path)
        if not all(prim and UsdPhysics.RigidBodyAPI(prim)
                   and UsdPhysics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get()
                   for prim in (pipe, tank)) or pipe == tank:
            raise ValueError('배관과 IBC는 서로 다른 활성 강체여야 합니다.')
        if not mating or not UsdGeom.Xformable(mating):
            raise ValueError('배관 안착 기준 프림이 필요합니다.')
        if not mating.GetPath().HasPrefix(pipe.GetPath()):
            raise ValueError('안착 기준은 해당 작업장 배관 본체 아래에 있어야 합니다.')

        self._check_joint_availability(station_id, tanks[0], UsdPhysics)
        if world_frames is None:
            sample_time = Usd.TimeCode.Default() if time_code is None else Usd.TimeCode(time_code)
            cache = UsdGeom.XformCache(sample_time)
            anchor, pipe_world, tank_world = (
                cache.GetLocalToWorldTransform(prim) for prim in (mating, pipe, tank)
            )
        else:
            # PhysX 행렬은 열 벡터, USD 행렬은 행 벡터 규약이다.
            anchor, pipe_world, tank_world = (
                Gf.Matrix4d(matrix.T.tolist()) for matrix in world_frames
            )
        frames = tuple(_local_frame(anchor, body) for body in (pipe_world, tank_world))
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            joint = UsdPhysics.FixedJoint.Define(stage, binding.joint_path)
            enabled = joint.CreateJointEnabledAttr()
            _require_authored(enabled.Set(False))
            _require_authored(joint.CreateBody0Rel().SetTargets([pipe.GetPath()]))
            _require_authored(joint.CreateBody1Rel().SetTargets([tank.GetPath()]))
            _require_authored(joint.CreateBreakForceAttr().Set(float('inf')))
            _require_authored(joint.CreateBreakTorqueAttr().Set(float('inf')))
            for (position, rotation), pos_attr, rot_attr in zip(
                frames,
                (joint.CreateLocalPos0Attr(), joint.CreateLocalPos1Attr()),
                (joint.CreateLocalRot0Attr(), joint.CreateLocalRot1Attr()),
                strict=True,
            ):
                _require_authored(pos_attr.Set(position))
                _require_authored(rot_attr.Set(rotation))
            _require_authored(enabled.Set(True))

    def _check_joint_availability(self, station_id: str, tank_path: str, physics) -> None:
        for key, binding in self._bindings.items():
            prim = self._stage.GetPrimAtPath(binding.joint_path)
            if not prim:
                continue
            joint = physics.FixedJoint(prim)
            if not joint:
                raise ValueError(f'런타임 관절 경로가 이미 사용 중입니다. {binding.joint_path}')
            if not joint.GetJointEnabledAttr().Get():
                continue
            targets = [str(path) for path in joint.GetBody1Rel().GetTargets()]
            if key == station_id or any(path == tank_path or path.startswith(tank_path + '/')
                                        for path in targets):
                raise ValueError('해당 작업장 또는 IBC에 활성 커플러가 이미 있습니다.')

    def disconnect(self, station_id: str) -> None:
        """세션 레이어에서 커플러 관절을 비활성화한다."""
        from pxr import Usd, UsdPhysics

        binding = self._bindings[station_id]
        joint = UsdPhysics.FixedJoint.Get(self._stage, binding.joint_path)
        if joint:
            with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
                _require_authored(joint.GetJointEnabledAttr().Set(False))


def _local_frame(anchor, body):
    from pxr import Gf

    # USD 행 벡터 규약에 맞춰 동일한 월드 안착점을 두 강체의 로컬 좌표로 바꾼다.
    transform = Gf.Transform(anchor * body.GetInverse())
    if any(abs(value - 1.0) > 1e-6 for value in transform.GetScale()):
        raise ValueError('커플러 로컬 프레임의 스케일은 1이어야 합니다.')
    quat = transform.GetRotation().GetQuat()
    return Gf.Vec3f(*transform.GetTranslation()), Gf.Quatf(
        quat.GetReal(), Gf.Vec3f(*quat.GetImaginary()),
    )


def _require_authored(success: bool) -> None:
    if not success:
        raise RuntimeError('세션 레이어에 커플러 관절을 기록하지 못했습니다.')
