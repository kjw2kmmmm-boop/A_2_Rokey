"""물리 스텝의 IBC와 커플러 자세를 배치 및 안착 관측으로 변환한다."""

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from math import acos, cos, isfinite

import numpy as np

from .task_ros_bridge import TankPlacement

IBC_COUPLING_NECK = '/ibc_tank/TopValve/OutletNeck'


@dataclass(frozen=True)
class PlacementLimits:
    """시설 배치 및 커플러 안착의 위치(m)와 각도(rad) 허용 오차."""

    xy_m: float
    floor_m: float
    yaw_rad: float
    seat_xy_m: float
    seat_z_m: float
    seat_tilt_rad: float

    def __post_init__(self) -> None:
        if not all(isfinite(value) and value > 0 for value in vars(self).values()):
            raise ValueError('배치 및 안착 허용값은 양의 유한값이어야 합니다.')


def rigid_matrix(position, quaternion) -> np.ndarray:
    """Isaac의 위치와 wxyz 쿼터니언을 열 벡터 방식의 행렬로 변환한다."""
    position, quaternion = np.asarray(position), np.asarray(quaternion)
    norm = np.linalg.norm(quaternion)
    if position.shape != (3,) or quaternion.shape != (4,) or not (
            np.isfinite(position).all() and isfinite(norm) and norm > 0):
        raise ValueError('강체 자세 관측이 유효하지 않습니다.')
    w, x, y, z = quaternion / norm
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ]
    matrix[:3, 3] = position
    return matrix


class IbcPlacementObserver:
    """실측 위치와 자세로 IBC를 식별하고 네 안착점 전체를 확인한다."""

    def __init__(self, slots, tank_paths: Mapping[str, str], floors: Mapping[str, float],
                 coupler_paths: Mapping[str, str], necks, seats,
                 world_matrix: Callable[[str], np.ndarray | None],
                 limits: PlacementLimits,
                 neck_exposed: Callable[[str], bool] | None = None,
                 sleeve_radius_m: Mapping[str, float] | None = None) -> None:
        self.slots, self.tank_paths, self.floors = slots, tank_paths, floors
        self._couplers, self._necks, self._seats = coupler_paths, necks, seats
        self._read, self.limits = world_matrix, limits
        self._neck_exposed = neck_exposed
        self._sleeve_radius_m = sleeve_radius_m

    @classmethod
    def from_isaac(cls, stage, slots, coupler_paths, limits: PlacementLimits):
        """기존 USD 배치 기준과 초기화된 PhysX 강체 관측을 바인딩한다."""
        from isaacsim.core.prims import SingleRigidPrim
        from pxr import UsdGeom, UsdPhysics

        cache = UsdGeom.XformCache()

        def authored(path):
            prim = stage.GetPrimAtPath(path)
            if not prim:
                raise ValueError(f'시설 관측 프림이 없습니다. {path}')
            return np.asarray(cache.GetLocalToWorldTransform(prim)).T

        tank_paths = {name: slot.usd_prim_path for name, slot in slots.items()
                      if name not in ('A', 'B')}
        floors = {name: authored(slot.usd_prim_path)[2, 3] for name, slot in slots.items()}
        necks, seats, bodies, sleeves = {}, {}, {}, {}
        for path in (*tank_paths.values(), *coupler_paths.values()):
            # 기본값(True)은 xformOpOrder를 translate/orient/scale로 바꿔서, 커플러의
            # rotateZ·stroke 동작이 더 이상 반영되지 않는다. 읽기만 하므로 원래 순서를 유지한다.
            bodies[path] = SingleRigidPrim(prim_path=path, reset_xform_properties=False)
            bodies[path].initialize()
        for path in tank_paths.values():
            neck_path = path + IBC_COUPLING_NECK
            local = np.linalg.inv(authored(path)) @ authored(neck_path)
            neck_prim = stage.GetPrimAtPath(neck_path)
            cylinder = UsdGeom.Cylinder(neck_prim)
            if cylinder:
                if cylinder.GetAxisAttr().Get() != 'Z':
                    raise ValueError(f'IBC 주입구 축이 Z가 아닙니다. {neck_path}')
                lip_z = cylinder.GetHeightAttr().Get() / 2
                radius = cylinder.GetRadiusAttr().Get()
            else:
                # 새 IBC는 주입구를 Z축 기준의 볼록 충돌 메시로 구성한다.
                neck_world_inverse = np.linalg.inv(authored(neck_path))
                collision_points = []
                for child in neck_prim.GetChildren():
                    if not child.IsA(UsdGeom.Mesh) or not child.HasAPI(UsdPhysics.CollisionAPI):
                        continue
                    points = np.asarray(UsdGeom.Mesh(child).GetPointsAttr().Get(), dtype=float)
                    if points.ndim != 2 or points.shape[1] != 3 or not len(points):
                        raise ValueError(f'IBC 주입구 충돌 메시가 비었습니다. {child.GetPath()}')
                    to_neck = neck_world_inverse @ authored(str(child.GetPath()))
                    collision_points.append((points @ to_neck[:3, :3].T) + to_neck[:3, 3])
                if not collision_points:
                    raise ValueError(f'IBC 주입구 충돌 메시가 없습니다. {neck_path}')
                points = np.concatenate(collision_points)
                lip_z = float(np.max(points[:, 2]))
                radius = float(np.max(np.linalg.norm(points[:, :2], axis=1)))
                if not (isfinite(lip_z) and isfinite(radius) and lip_z > 0 and radius > 0):
                    raise ValueError(f'IBC 주입구 충돌 형상이 유효하지 않습니다. {neck_path}')
            necks[path] = local, lip_z, radius
        for station, path in coupler_paths.items():
            relative = np.linalg.inv(authored(path))
            seats[station] = (relative @ authored(path + '/MatingPoint'),
                              np.stack([(relative @ authored(path + f'/SeatContact_{i}'))[:, 3]
                                        for i in range(4)], axis=1))

            wall_path = path + '/CollisionShapes/Wall_00'
            wall = UsdGeom.Mesh(stage.GetPrimAtPath(wall_path))
            points = wall.GetPointsAttr().Get() if wall else None
            if points is None or not len(points):
                raise ValueError(f'커플러 슬리브 내경을 확인할 수 없습니다. {wall_path}')
            local_wall = relative @ authored(wall_path)
            # 내측 벽의 평면은 꼭짓점 반지름보다 중심 쪽에 있다.
            radial = (local_wall @ np.array([(*point, 1.0) for point in points]).T)[:2].T
            radii = np.linalg.norm(radial, axis=1)
            inner = np.unique(radial[np.isclose(radii, radii.min())], axis=0)
            if len(inner) != 2:
                raise ValueError(f'커플러 슬리브 내측 단면이 바뀌었습니다. {wall_path}')
            edge = inner[1] - inner[0]
            sleeves[station] = abs(inner[0, 0] * edge[1] - inner[0, 1] * edge[0]) / (
                np.linalg.norm(edge))

        def read(path):
            position, quaternion = bodies[path].get_world_pose()
            return rigid_matrix(position, quaternion)

        return cls(slots, tank_paths, floors, coupler_paths, necks, seats, read, limits,
                   sleeve_radius_m=sleeves)

    def body_matrix(self, path: str) -> np.ndarray | None:
        """강체 자세를 읽을 수 없는 물리 스텝에서는 관측 없음으로 처리한다."""
        try:
            matrix = self._read(path)
            if matrix is not None and matrix.shape == (4, 4) and np.isfinite(matrix).all():
                return matrix
        except (RuntimeError, TypeError, ValueError):
            return None
        return None

    def tank_xyz(self, tank_id: str) -> np.ndarray | None:
        """등록된 IBC 강체의 세계 좌표를 m 단위로 읽는다."""
        body = self.body_matrix(self.tank_paths[tank_id])
        return None if body is None else body[:3, 3]

    def vacant(self, site: str, *, except_tank: str) -> bool:
        """다른 IBC의 위치를 전부 읽었고 도킹 위치가 비었는지 확인한다."""
        slot = self.slots[site]
        for tank_id in self.tank_paths:
            if tank_id == except_tank:
                continue
            position = self.tank_xyz(tank_id)
            if position is None or np.linalg.norm(position[:2] - (slot.x_m, slot.y_m)
                                                   ) <= self.limits.xy_m:
                return False
        return True

    def tank_at(self, site: str) -> str | None:
        """위치·높이·방향이 맞고 다른 IBC가 겹치지 않을 때 IBC ID를 반환한다."""
        slot = self.slots[site]
        near = []
        for tank_id, path in self.tank_paths.items():
            body = self.body_matrix(path)
            if body is None:
                return None
            if np.linalg.norm(body[:2, 3] - (slot.x_m, slot.y_m)) <= self.limits.xy_m:
                near.append((tank_id, body))
        if len(near) != 1:
            return None
        tank_id, body = near[0]
        heading = (cos(slot.yaw_rad), np.sin(slot.yaw_rad))
        # 기존 팔레트는 양쪽으로 포크가 진입하며 주입구는 상단 중앙이다.
        if (abs(body[2, 3] - self.floors[site]) > self.limits.floor_m
                or body[2, 2] < cos(self.limits.yaw_rad)
                or abs(body[:2, 0] @ heading) < cos(self.limits.yaw_rad)):
            return None
        return tank_id

    def __call__(self, station: str, tank_id: str) -> TankPlacement | None:
        """배치와 별도로 안착을 확인하고 관절 생성에 같은 자세 샘플을 전달한다."""
        if tank_id != self.tank_at(station):
            return None
        path = self.tank_paths[tank_id]
        if self._neck_exposed is not None and not self._neck_exposed(path):
            return TankPlacement(path, coupling_blocked='IBC 주입구 캡 충돌체가 활성 상태입니다.')
        neck_local, lip_z, radius = self._necks[path]
        if self._sleeve_radius_m is not None and radius >= self._sleeve_radius_m[station]:
            return TankPlacement(
                path, coupling_blocked='IBC 주입구 외경이 커플러 슬리브 내경보다 큽니다.')
        coupler = self._couplers[station]
        tank_world, pipe_world = self.body_matrix(path), self.body_matrix(coupler)
        if tank_world is None or pipe_world is None:
            return None
        mating, markers = self._seats[station]
        neck_from_pipe = np.linalg.inv(tank_world @ neck_local) @ pipe_world
        anchor = neck_from_pipe @ mating
        points = neck_from_pipe @ markers
        offset = np.linalg.norm(anchor[:2, 3])
        tilt = acos(float(np.clip(anchor[2, 2], -1, 1)))
        if self._sleeve_radius_m is not None:
            # 수직 겹침 길이를 목 전체 높이로 잡아 기울어진 삽입도 보수적으로 확인한다.
            radial_limit = self._sleeve_radius_m[station]
            engagement_shift = 2 * lip_z * np.sin(tilt)
            if radius + offset + engagement_shift >= radial_limit:
                return TankPlacement(path)
        if (offset > self.limits.seat_xy_m
                or tilt > self.limits.seat_tilt_rad
                or np.any(np.abs(points[2] - lip_z) > self.limits.seat_z_m)
                or np.any(np.linalg.norm(points[:2], axis=0) > radius)):
            return TankPlacement(path)
        return TankPlacement(path, coupler + '/MatingPoint',
                             (pipe_world @ mating, pipe_world, tank_world))
