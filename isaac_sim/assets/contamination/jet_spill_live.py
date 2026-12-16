"""Horizontal parabolic jet spill controller for the IBC bottom lever."""
import math
from pathlib import Path

import numpy as np

STEP = 0.01
# 시연용 설정. 첫 착지부터 시뮬레이션 시간으로 계산한다.
SPREAD_SECONDS = 3.0
HEIGHT_SCALE = 0.12
MAX_HEIGHT_M = 0.002
GRAVITY = 9.81
DROP_R = 0.0035
IMPACT_OFFSET = DROP_R
SURFACE_Z_OFFSET = 0.0002

# 시연용 분출 판정 전용. TM의 밸브 잠금 확인과 독립적이다.
JET_STOP_DEG = 12.0
JET_RESTART_DEG = 15.0
LEVER_CLOSED_DEG = 0.0
LEVER_OPEN_DEG = -90.0
MAX_RANGE_M = 1.0
MAX_SPREAD_RADIUS_M = 0.3
MAX_MESH_RADIUS_M = 0.2
MIN_MESH_RADIUS_M = 0.015

DEFAULT_RATE = 25
DEFAULT_SPLASH_LIFETIME_SEC = 1.0
DEFAULT_MAX_SPLASHES = 24
CIRCLE_SEGMENTS = 24
GREEN_RGB = (0.008, 0.034, 0.014)


def compute_jet_params(
    lever_angle_deg: float,
    max_range_m: float = MAX_RANGE_M,
    max_spread_radius_m: float = MAX_SPREAD_RADIUS_M,
    max_mesh_radius_m: float = MAX_MESH_RADIUS_M,
    min_mesh_radius_m: float = MIN_MESH_RADIUS_M,
) -> tuple[float, float, float, float]:
    """Map bottom lever angle (0 to -90 deg) to opening, range, spread, and mesh radius."""
    clamped_deg = max(LEVER_OPEN_DEG, min(LEVER_CLOSED_DEG, float(lever_angle_deg)))
    opening = -clamped_deg / abs(LEVER_OPEN_DEG)
    range_m = opening * max(0.0, float(max_range_m))
    spread_radius_m = opening * max(0.0, float(max_spread_radius_m))
    mesh_radius_m = max(float(min_mesh_radius_m), opening * max(0.0, float(max_mesh_radius_m)))
    return opening, range_m, spread_radius_m, mesh_radius_m


class JetSpillModel:
    """Pure-Python/NumPy parabolic droplet emitter and persistent floor spill model."""

    def __init__(
        self,
        floor,
        splash_lifetime_sec: float = DEFAULT_SPLASH_LIFETIME_SEC,
        max_splashes: int = DEFAULT_MAX_SPLASHES,
        seed: int = 410,
    ):
        self.floor = floor
        self.emitter = (0.0, 0.0, floor.z + 0.35)
        self.direction_xy = (1.0, 0.0)
        self.lever_angle_deg = 0.0
        self.max_range_m = MAX_RANGE_M
        self.max_spread_radius_m = MAX_SPREAD_RADIUS_M
        self.max_mesh_radius_m = MAX_MESH_RADIUS_M
        self.rate = DEFAULT_RATE
        self.leaking = False
        self.splash_lifetime_sec = max(0.05, float(splash_lifetime_sec))
        self.max_splashes = max(1, int(max_splashes))
        self.tick = 0
        self.born: list[tuple[float, float, float, float, float, float, float]] = []
        # 기존 바닥 모델은 착지와 확산만 담당한다. 자체 낙하 방출은 꺼 둔다.
        if __package__:
            from .spill_live import CELL, THRESHOLD, SpillModel
        else:
            from spill_live import CELL, THRESHOLD, SpillModel
        self.puddle = SpillModel(floor)
        self.cell_m = CELL
        self.threshold = THRESHOLD
        self.freeze_tick = None
        self.jet_open = False
        self.rng = np.random.default_rng(seed)
        self._amount = 0.0

    def _fall_time(self, z0: float) -> float:
        height = z0 - (self.floor.z + IMPACT_OFFSET)
        if height <= 0.0:
            return 0.0
        return math.sqrt(2.0 * height / GRAVITY)

    def step(self) -> None:
        self.tick += 1
        now = self.tick * STEP

        opening, range_m, spread_r, mesh_r = compute_jet_params(
            self.lever_angle_deg,
            self.max_range_m,
            self.max_spread_radius_m,
            self.max_mesh_radius_m,
        )

        angle = self.lever_angle_deg
        if not self.leaking or not math.isfinite(angle) or angle >= -JET_STOP_DEG:
            self.jet_open = False
        elif angle <= -JET_RESTART_DEG:
            self.jet_open = True

        if self.jet_open and self.rate > 0 and opening > 0.0:
            self._amount += self.rate * STEP
            while self._amount >= 1.0:
                self._amount -= 1.0
                x0, y0, z0 = self.emitter
                fall_time = self._fall_time(z0)
                if fall_time > 0.0:
                    dx_dir, dy_dir = self.direction_xy
                    theta = float(self.rng.uniform(0.0, 2.0 * math.pi))
                    rho = spread_r * math.sqrt(float(self.rng.uniform(0.0, 1.0)))
                    land_x = x0 + dx_dir * range_m + rho * math.cos(theta)
                    land_y = y0 + dy_dir * range_m + rho * math.sin(theta)
                    vx = (land_x - x0) / fall_time
                    vy = (land_y - y0) / fall_time
                    self.born.append((now, x0, y0, z0, vx, vy, mesh_r))
        else:
            self._amount = 0.0

        airborne = []
        for drop in self.born:
            born, x0, y0, z0, vx, vy, hit_r = drop
            age = now - born
            z = z0 - 0.5 * GRAVITY * age * age
            if z > self.floor.z + IMPACT_OFFSET:
                airborne.append(drop)
                continue
            fall_time = self._fall_time(z0)
            hit_x = x0 + vx * fall_time
            hit_y = y0 + vy * fall_time
            if self._frozen():
                # 경계 고정 후에는 이미 보이는 셀의 중첩만 허용한다.
                i, j = np.rint(np.array([hit_x, hit_y]) / self.cell_m).astype(int) - self.puddle.grid_min
                rows, cols = self.puddle.h.shape
                if not (0 <= i < cols and 0 <= j < rows and self.puddle.h[j, i] >= self.threshold):
                    continue
            self.puddle._deposit(hit_x, hit_y)
            if self.freeze_tick is None and self.puddle.landed:
                self.freeze_tick = self.tick + round(SPREAD_SECONDS / STEP)
        self.born = airborne
        if self.puddle.landed:
            if self._frozen():
                if self.puddle.cleaning:
                    x, y, radius, rate = self.puddle.cleaning
                    self.puddle._clean_step(x, y, radius, rate * STEP)
            else:
                self.puddle.step()
            # 시연 중 계속 분출돼도 청소할 깊이가 무한히 증가하지 않게 제한한다.
            np.minimum(self.puddle.h, MAX_HEIGHT_M / HEIGHT_SCALE, out=self.puddle.h)

    def _frozen(self):
        return self.freeze_tick is not None and self.tick >= self.freeze_tick

    def droplets(self) -> np.ndarray:
        now = self.tick * STEP
        if not self.born:
            return np.zeros((0, 3), dtype=np.float32)
        positions = []
        for born, x0, y0, z0, vx, vy, _ in self.born:
            age = now - born
            positions.append((x0 + vx * age, y0 + vy * age, z0 - 0.5 * GRAVITY * age * age))
        return np.asarray(positions, dtype=np.float32).reshape(-1, 3)

    def mesh(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        points, indices = self.puddle.mesh()
        # 바닥과 겹치지 않도록 원본 모델의 표면 오프셋을 보존한다.
        base = self.floor.z + 0.00015
        points[:, 2] = np.minimum(base + (points[:, 2] - base) * HEIGHT_SCALE,
                                  self.floor.z + MAX_HEIGHT_M)
        return points, indices, np.full(indices.size // 4, 4, dtype=np.int32)


class FloorSurface:
    """Top face of the designated horizontal USD Cube."""

    def __init__(self, prim):
        from pxr import Gf, UsdGeom

        if not prim or not prim.IsA(UsdGeom.Cube):
            raise ValueError("Select a horizontal floor Cube (for example /World/Floor/Slab).")
        self.to_world = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
        x, y, z = (
            self.to_world.TransformDir(axis)
            for axis in (Gf.Vec3d.XAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.ZAxis())
        )
        if (
            abs(x[2]) > 1e-8
            or abs(y[2]) > 1e-8
            or math.hypot(z[0], z[1]) > 1e-8
            or z[2] <= 0
            or self.to_world.GetDeterminant() == 0
        ):
            raise ValueError("The designated floor Cube must be horizontal and Z-up.")
        self.to_local = self.to_world.GetInverse()
        self.half = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2.0
        self.z = self.to_world.Transform(Gf.Vec3d(0, 0, self.half))[2]

    def contains(self, x: float, y: float) -> bool:
        from pxr import Gf

        p = self.to_local.Transform(Gf.Vec3d(x, y, self.z))
        return abs(p[0]) <= self.half and abs(p[1]) <= self.half


def _extent(points: np.ndarray):
    from pxr import Gf

    box = (points.min(axis=0), points.max(axis=0)) if len(points) else [(0.0, 0.0, 0.0)] * 2
    return [Gf.Vec3f(*(float(v) for v in p)) for p in box]


class JetSpillController:
    """Live Kit controller for Jet_Spill.usda, optionally bound to IBC BottomHandle."""

    def __init__(
        self,
        stage,
        path: str = "/World/JetSpill",
        floor_path: str | None = None,
        bottom_handle_path: str | None = None,
    ):
        from pxr import UsdGeom

        self.stage = stage
        self.path = path
        self.root = stage.GetPrimAtPath(path)
        if not self.root or not self.root.GetChild("Puddle"):
            raise ValueError(f"Place Jet_Spill.usda at {path} first.")
        if floor_path is None:
            slab = stage.GetPrimAtPath("/World/Floor/Slab")
            floor_path = "/World/Floor/Slab" if slab else "/World/Floor"
        self.floor = FloorSurface(stage.GetPrimAtPath(floor_path))
        self.bound_handle = bool(bottom_handle_path)
        self.bottom_handle = stage.GetPrimAtPath(bottom_handle_path) if bottom_handle_path else None
        self.mesh = UsdGeom.Mesh(self.root.GetChild("Puddle"))
        self.drops = UsdGeom.PointInstancer(self.root.GetChild("Droplets"))
        self.model = JetSpillModel(self.floor)
        self.accumulator = 0.0
        self.subscription = None
        self.draw()

    def start(self, lever_angle_deg: float | None = None, rate: int | None = None) -> None:
        from pxr import Usd

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if lever_angle_deg is not None:
                self.root.GetAttribute("spill:leverAngleDeg").Set(float(lever_angle_deg))
            if rate is not None:
                self.root.GetAttribute("spill:rate").Set(int(rate))
            self.root.GetAttribute("spill:leaking").Set(True)

    def set_lever_angle(self, lever_angle_deg: float) -> None:
        from pxr import Usd

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.root.GetAttribute("spill:leverAngleDeg").Set(float(lever_angle_deg))

    def resolve(self) -> None:
        """Stop emitting new droplets; airborne droplets finish falling."""
        from pxr import Usd

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.root.GetAttribute("spill:leaking").Set(False)

    def reset(self) -> None:
        self.resolve()
        self.model = JetSpillModel(self.floor)
        self.accumulator = 0.0
        self.draw()

    def _read_bottom_handle_deg(self) -> float | None:
        if not self.bottom_handle or not self.bottom_handle.IsValid():
            return None
        from pxr import UsdGeom

        cache = UsdGeom.XformCache()
        handle_world = cache.GetLocalToWorldTransform(self.bottom_handle)
        parent = self.bottom_handle.GetParent()
        base = parent.GetChild("Base") if parent else None
        ref_prim = base if (base and base.IsValid()) else parent
        if ref_prim and ref_prim.IsValid():
            rel = handle_world * cache.GetLocalToWorldTransform(ref_prim).GetInverse()
        else:
            rel = UsdGeom.Xformable(self.bottom_handle).GetLocalTransformation()
        rot_z_rad = math.atan2(rel[0][1], rel[0][0])
        return math.degrees(rot_z_rad)

    def draw(self) -> None:
        from pxr import Gf, Usd, UsdGeom, Vt

        points, indices, counts = self.model.mesh()
        drops = self.model.droplets()
        cache = UsdGeom.XformCache()

        for geom, values in ((self.mesh, points), (self.drops, drops)):
            inverse = np.asarray(cache.GetLocalToWorldTransform(geom.GetPrim()).GetInverse())
            local = (values @ inverse[:3, :3] + inverse[3, :3]).astype(np.float32) if len(values) else values
            if geom == self.mesh:
                points = local
            else:
                drops = local

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
            self.mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(indices))
            self.mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(counts))
            self.mesh.CreateExtentAttr().Set(_extent(points))
            self.drops.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(drops))
            self.drops.GetProtoIndicesAttr().Set(Vt.IntArray(len(drops), 0))
            box = _extent(drops)
            if len(drops):
                radius = Gf.Vec3f(DROP_R)
                box = [box[0] - radius, box[1] + radius]
            self.drops.CreateExtentAttr().Set(box)

    def advance(self, dt: float) -> None:
        from pxr import Gf, UsdGeom

        self.model.leaking = bool(self.root.GetAttribute("spill:leaking").Get())
        self.model.rate = int(self.root.GetAttribute("spill:rate").Get() or DEFAULT_RATE)
        self.model.max_range_m = float(self.root.GetAttribute("spill:maxRangeM").Get() or MAX_RANGE_M)
        self.model.max_spread_radius_m = float(
            self.root.GetAttribute("spill:maxSpreadRadiusM").Get() or MAX_SPREAD_RADIUS_M
        )
        self.model.max_mesh_radius_m = float(
            self.root.GetAttribute("spill:maxMeshRadiusM").Get() or MAX_MESH_RADIUS_M
        )

        handle_deg = self._read_bottom_handle_deg()
        if self.bound_handle and handle_deg is None:
            self.model.lever_angle_deg = LEVER_CLOSED_DEG
        elif handle_deg is not None:
            self.model.lever_angle_deg = handle_deg
        else:
            self.model.lever_angle_deg = float(self.root.GetAttribute("spill:leverAngleDeg").Get() or 0.0)

        if self.model.leaking:
            xf = UsdGeom.XformCache().GetLocalToWorldTransform(self.root)
            pos = xf.ExtractTranslation()
            self.model.emitter = (float(pos[0]), float(pos[1]), float(pos[2]))
            forward = xf.TransformDir(Gf.Vec3d(1.0, 0.0, 0.0))
            horiz_len = math.hypot(forward[0], forward[1])
            if horiz_len > 1e-8:
                self.model.direction_xy = (float(forward[0] / horiz_len), float(forward[1] / horiz_len))

        if not (self.model.leaking or self.model.born or self.model.puddle.landed):
            return

        self.accumulator += dt
        steps = min(int((self.accumulator + 1e-12) / STEP), 25)
        self.accumulator -= steps * STEP
        for _ in range(steps):
            self.model.step()
        if steps:
            self.draw()

    def attach(self):
        import omni.kit.app
        import omni.usd

        def update(event):
            if omni.usd.get_context().get_stage() != self.stage:
                self.detach()
                return
            self.advance(float(event.payload["dt"]))

        if self.subscription is None:
            stream = omni.kit.app.get_app().get_update_event_stream()
            self.subscription = stream.create_subscription_to_pop(update, name="Jet Spill")
        return self

    def detach(self) -> None:
        self.subscription = None


def install(
    path: str = "/World/JetSpill",
    floor_path: str | None = None,
    bottom_handle_path: str | None = None,
) -> JetSpillController:
    """Attach the live horizontal jet spill controller to the active USD stage."""
    import omni.usd

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open a USD stage first.")
    return JetSpillController(stage, path, floor_path, bottom_handle_path).attach()
