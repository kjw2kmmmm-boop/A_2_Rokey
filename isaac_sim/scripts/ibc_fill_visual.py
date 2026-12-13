"""안착된 IBC 안에서만 주입 방울과 하부부터 차오르는 색을 표시한다."""

from math import cos, pi, sin, sqrt
from pathlib import Path

from solvent.facility.fill_model import DEFAULT_TARGET_VOLUME_L, validate_volume_l

_VISUAL_STEP_SEC = 1 / 20
_DROP_RATE_HZ = 90
_GRAVITY_MPS2 = 9.81
_STREAM_RADIUS_M = .012
# 기존 주입 검토 에셋과 동일한 액면 범위. 기준은 IBC 팔레트 원점(m).
_BOTTOM_M = .17
_FILL_HEIGHT_M = .80
_HALF_WIDTH_M = .473
_HALF_DEPTH_M = .333
_CORNER_M = .078
_SPILL_ASSET = Path(__file__).resolve().parents[1] / 'assets/contamination/Viscous_Spill.usda'


def stream_positions(age_sec: float, inlet, surface_z: float, radius_m: float) -> list[tuple]:
    """안착점에서 낙하하며 액면에 닿기 전인 방울의 IBC 로컬 위치를 계산한다."""
    inlet_x, inlet_y, inlet_z = inlet
    fall_m = inlet_z - surface_z - radius_m
    if age_sec <= 0 or fall_m <= 0:
        return []
    flight_sec = sqrt(2 * fall_m / _GRAVITY_MPS2)
    last = int(age_sec * _DROP_RATE_HZ)
    first = max(1, int((age_sec - flight_sec) * _DROP_RATE_HZ) + 1)
    points = []
    for index in range(first, last + 1):
        age = age_sec - index / _DROP_RATE_HZ
        angle = index * pi * (3 - sqrt(5))
        offset = _STREAM_RADIUS_M * sqrt(((index * 17) % 97) / 96)
        points.append((inlet_x + offset * cos(angle), inlet_y + offset * sin(angle),
                       inlet_z - _GRAVITY_MPS2 * age * age / 2))
    return points


def _liquid_ring(z_m: float) -> list[tuple[float, float, float]]:
    points = []
    for corner, (sign_x, sign_y) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for index in range(7):
            angle = corner * pi / 2 + index * pi / 12
            points.append((sign_x * (_HALF_WIDTH_M - _CORNER_M) + _CORNER_M * cos(angle),
                           sign_y * (_HALF_DEPTH_M - _CORNER_M) + _CORNER_M * sin(angle), z_m))
    return points


class IbcFillVisual:
    """공급 관측과 주입량을 세션 레이어의 시각 효과로 반영한다."""

    def __init__(self, stage) -> None:
        self._stage = stage
        self._tanks = {}
        self._active = {}

    def update(self, station: str, tank_path: str | None, volume_l: float, *,
               inlet, now_sec: float) -> None:
        """주입량을 표시하고, 안착점이 있는 공급 상태에서만 방울을 그린다."""
        from pxr import Usd

        active = self._active.get(station)
        emitting = tank_path is not None and inlet is not None
        if active is not None and (not emitting or active[0] != tank_path):
            self._clear_station(station)
            active = None
        if tank_path is None or (volume_l == 0 and not emitting and tank_path not in self._tanks):
            return
        if emitting and active is None:
            active = tank_path, now_sec
            self._active[station] = active
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            if tank_path not in self._tanks:
                self._tanks[tank_path] = _TankVisual(self._stage, tank_path)
            visual = self._tanks[tank_path]
            if visual.updated_sec + _VISUAL_STEP_SEC <= now_sec or not emitting:
                visual.draw(volume_l, inlet, now_sec - active[1] if emitting else 0.)
                visual.updated_sec = now_sec

    def _clear_station(self, station: str) -> None:
        from pxr import Usd

        tank_path, _ = self._active.pop(station)
        with Usd.EditContext(self._stage, self._stage.GetSessionLayer()):
            if tank_path in self._tanks:
                visual = self._tanks[tank_path]
                visual.draw(visual.volume_l or 0., None, 0.)

    def close(self) -> None:
        """주입 중이던 방울을 지우고 이미 채워진 액면을 보존한다."""
        for station in tuple(self._active):
            self._clear_station(station)


class _TankVisual:
    def __init__(self, stage, tank_path):
        from pxr import UsdGeom, UsdShade

        root = tank_path + '/RuntimeFillVisual'
        UsdGeom.Xform.Define(stage, root)
        material = UsdShade.Material.Define(stage, root + '/LiquidMaterial')
        material.GetPrim().GetReferences().AddReference(str(_SPILL_ASSET), '/Spill/LiquidMaterial')
        self.drops = UsdGeom.PointInstancer.Define(stage, root + '/Droplets')
        prototype = UsdGeom.Sphere.Define(stage, root + '/Droplets/Drop')
        prototype.GetPrim().GetReferences().AddReference(
            str(_SPILL_ASSET), '/Spill/Droplets/Prototypes/Drop')
        self.radius_m = prototype.GetRadiusAttr().Get()
        self.drops.CreatePrototypesRel().SetTargets([prototype.GetPath()])
        UsdShade.MaterialBindingAPI.Apply(prototype.GetPrim()).Bind(material)

        self.mesh = UsdGeom.Mesh.Define(stage, root + '/Liquid')
        self.mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        self.mesh.CreateDoubleSidedAttr(True)
        self.base = _liquid_ring(_BOTTOM_M)
        count = len(self.base)
        indices = list(reversed(range(count))) + list(range(count, 2 * count))
        for index in range(count):
            following = (index + 1) % count
            indices.extend((index, following, following + count, index + count))
        self.mesh.CreateFaceVertexCountsAttr([count, count] + [4] * count)
        self.mesh.CreateFaceVertexIndicesAttr(indices)
        UsdShade.MaterialBindingAPI.Apply(self.mesh.GetPrim()).Bind(material)
        self.opacity = stage.GetPrimAtPath(
            tank_path + '/ibc_tank/Looks/IBCWhite/Surface').GetAttribute('inputs:opacity')
        self.original_opacity = self.opacity.Get()
        self.volume_l = None
        self.updated_sec = float('-inf')
        self.draw_drops([])

    def draw(self, volume_l, inlet, age_sec):
        from pxr import Gf, Vt

        volume_l = validate_volume_l(volume_l)
        surface_z = _BOTTOM_M + _FILL_HEIGHT_M * volume_l / DEFAULT_TARGET_VOLUME_L
        if self.volume_l != volume_l:
            points = self.base + _liquid_ring(surface_z)
            self.mesh.CreatePointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*p) for p in points]))
            self.mesh.CreateExtentAttr().Set(Vt.Vec3fArray([
                Gf.Vec3f(-_HALF_WIDTH_M, -_HALF_DEPTH_M, _BOTTOM_M),
                Gf.Vec3f(_HALF_WIDTH_M, _HALF_DEPTH_M, surface_z),
            ]))
            if volume_l > 0:
                self.mesh.MakeVisible()
            else:
                self.mesh.MakeInvisible()
            self.volume_l = volume_l
        opacity = .16 if volume_l > 0 or inlet is not None else self.original_opacity
        if self.opacity.Get() != opacity:
            self.opacity.Set(opacity)
        self.draw_drops(stream_positions(age_sec, inlet, surface_z, self.radius_m)
                        if inlet is not None else [])

    def draw_drops(self, points):
        from pxr import Gf, Vt

        if self.drops.GetPositionsAttr().Get() and not points:
            self.drops.GetPositionsAttr().Set([])
            self.drops.GetProtoIndicesAttr().Set([])
            self.drops.MakeInvisible()
        elif points:
            self.drops.CreatePositionsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*p) for p in points]))
            self.drops.CreateProtoIndicesAttr().Set(Vt.IntArray(len(points), 0))
            bounds = zip(*points)
            box = [(min(axis) - self.radius_m, max(axis) + self.radius_m) for axis in bounds]
            self.drops.CreateExtentAttr().Set(Vt.Vec3fArray(
                [Gf.Vec3f(*corner) for corner in zip(*box)]))
            self.drops.MakeVisible()
