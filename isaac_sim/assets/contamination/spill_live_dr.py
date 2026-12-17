"""Irregular translucent & reflective chemical spill controller for Isaac Sim DR."""
import math
import random
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

RATES = {"Weak": 1, "Medium": 5, "Strong": 50}
STEP = 0.01
CELL = 0.006
DROP_R = 0.0035
IMPACT_OFFSET = DROP_R
VOLUME = 4 * math.pi * DROP_R**3 / 3
THRESHOLD = 0.000055

# 바닥과 구분이 어렵고 조명 반사가 극대화되는 화학 폐액 색상 프리셋
CHEMICAL_PRESETS = [
    # 바닥 밝은 회색 타일과 명도가 거의 같아 OpenCV 색상/밝기 임계값으로는 절대 안 잡히는 프리셋
    {"name": "clear_solvent",   "color": (0.74, 0.75, 0.76), "opacity": 0.11, "roughness": 0.015, "ior": 1.38},
    {"name": "slightly_wet",    "color": (0.62, 0.64, 0.65), "opacity": 0.16, "roughness": 0.025, "ior": 1.34},
    {"name": "faint_yellowish", "color": (0.72, 0.70, 0.58), "opacity": 0.15, "roughness": 0.020, "ior": 1.43},
    {"name": "thin_acid_film",  "color": (0.68, 0.71, 0.72), "opacity": 0.13, "roughness": 0.018, "ior": 1.40},
]


class FloorSurface:
    """Top face of the designated horizontal USD Cube."""
    def __init__(self, prim):
        if not prim or not prim.IsA(UsdGeom.Cube):
            raise ValueError("Select a horizontal floor Cube (for example /World/Floor/Slab).")
        self.to_world = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
        x, y, z = (self.to_world.TransformDir(axis) for axis in
                   (Gf.Vec3d.XAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.ZAxis()))
        if (abs(x[2]) > 1e-8 or abs(y[2]) > 1e-8 or
                math.hypot(z[0], z[1]) > 1e-8 or z[2] <= 0 or self.to_world.GetDeterminant() == 0):
            raise ValueError("The designated floor Cube must be horizontal and Z-up.")
        self.to_local = self.to_world.GetInverse()
        self.half = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        self.z = self.to_world.Transform(Gf.Vec3d(0, 0, self.half))[2]

    def contains(self, x, y):
        p = self.to_local.Transform(Gf.Vec3d(x, y, self.z))
        return abs(p[0]) <= self.half and abs(p[1]) <= self.half


class IrregularSpillModel:
    """Anisotropic multi-scale spreading model for realistic irregular puddles."""
    def __init__(self, floor, seed=None):
        self.rate = 5
        self.floor = floor
        self.emitter = (0., 0., floor.z)
        self.grid_min = np.array([-32, -32])
        self.leaking = False
        self.cleaning = None
        self.tick = 0
        self.emitted = self.landed = 0
        self.born = []

        if seed is None:
            seed = random.randint(1, 999999)
        self.seed = seed
        self.rng = np.random.default_rng(seed)

        # 시드별 고유 바닥 균열/물길 주파수 및 미세 경사 생성 (원형 퍼짐 방지 핵심)
        self.waves = []
        for freq_scale in (4.0, 9.5, 18.0, 31.0, 47.0):
            angle = self.rng.uniform(0, 2 * math.pi)
            kx = freq_scale * math.cos(angle)
            ky = freq_scale * math.sin(angle)
            phase = self.rng.uniform(0, 2 * math.pi)
            weight = self.rng.uniform(0.7, 1.3)
            self.waves.append((kx, ky, phase, weight))

        # 공장 바닥의 미세 배수 경사 (한두 방향으로 더 길게 흘러가도록 유도)
        slope_angle = self.rng.uniform(0, 2 * math.pi)
        slope_mag = self.rng.uniform(0.000015, 0.000045)
        self.slope_x = slope_mag * math.cos(slope_angle)
        self.slope_y = slope_mag * math.sin(slope_angle)

        # 방울 낙하 시 튀는 방향 비대칭 분산
        self.spread_sx = self.rng.uniform(0.012, 0.032)
        self.spread_sy = self.rng.uniform(0.012, 0.032)

        self.h = np.zeros((65, 65))
        self._amount = 0
        self._grid()

    def _grid(self):
        rows, cols = self.h.shape
        self.x, self.y = np.meshgrid(
            (np.arange(cols) + self.grid_min[0]) * CELL,
            (np.arange(rows) + self.grid_min[1]) * CELL)
        inverse = np.asarray(self.floor.to_local)
        local_x = self.x*inverse[0,0] + self.y*inverse[1,0] + self.floor.z*inverse[2,0] + inverse[3,0]
        local_y = self.x*inverse[0,1] + self.y*inverse[1,1] + self.floor.z*inverse[2,1] + inverse[3,1]
        self.wettable = (np.abs(local_x) <= self.floor.half) & (np.abs(local_y) <= self.floor.half)

        # 다중 스케일 물길 필드 계산: 잘 흐르는 통로(0.14)와 막히는 거친 면(0.004)의 대비를 약 35배로 확대
        field = np.zeros_like(self.x)
        weight_sum = 0.0
        for kx, ky, phase, w in self.waves:
            field += w * np.sin(self.x * kx + self.y * ky + phase)
            weight_sum += w
        norm_field = field / max(weight_sum, 1e-6)  # roughly [-1, 1]

        # 비선형 채널링: 양수 구간은 물길로 확 뚫리고 음수 구간은 마찰로 버팀
        channel = np.clip((norm_field + 0.20) / 1.20, 0.0, 1.0) ** 3.2
        self.mobility = 0.004 + 0.138 * channel

        # 표면장력(Pinning) 임계값도 위치마다 다르게 주어 테두리가 울퉁불퉁하게 멈추도록 유도
        self.pinning = 0.000004 + 0.000038 * (1.0 - channel)

    def _deposit(self, x, y):
        if not self.floor.contains(x, y):
            return
        cell = np.rint(np.array([x, y]) / CELL).astype(int)
        if not self.landed:
            self.grid_min = cell - 32
            self._grid()
        i, j = cell - self.grid_min
        rows, cols = self.h.shape
        left, bottom = max(0, 16-i), max(0, 16-j)
        right, top = max(0, i+17-cols), max(0, j+17-rows)
        if left or right or bottom or top:
            self.h = np.pad(self.h, ((bottom, top), (left, right)))
            self.grid_min -= (left, bottom)
            self._grid()
        i, j = cell - self.grid_min
        if not self.wettable[j, i]:
            candidates = [(dx, dy) for dx in (-1,0,1) for dy in (-1,0,1)
                          if self.wettable[j+dy, i+dx]]
            if not candidates:
                return
            dx, dy = min(candidates, key=lambda pair:
                         math.hypot((cell[0]+pair[0])*CELL-x,(cell[1]+pair[1])*CELL-y))
            i, j = i+dx, j+dy
        self.h[j, i] += VOLUME / (CELL * CELL)
        self.landed += 1

    def step(self):
        self.tick += 1
        now = self.tick * STEP
        if self.leaking:
            self._amount += self.rate
            if self._amount >= 100:
                self._amount -= 100
                x, y, z = self.emitter
                if z > self.floor.z:
                    dx = self.rng.normal(0, self.spread_sx)
                    dy = self.rng.normal(0, self.spread_sy)
                    self.born.append((now, x, y, z, dx, dy))
                    self.emitted += 1
        else:
            self._amount = 0

        airborne = []
        for drop in self.born:
            born, x, y, z, dx, dy = drop
            if z - 4.905 * (now - born)**2 > self.floor.z + IMPACT_OFFSET:
                airborne.append(drop)
                continue
            self._deposit(x + dx, y + dy)
        self.born = airborne

        if self.tick % 2 == 0 and self.landed:
            h = self.h
            if max(h[1].max(), h[-2].max(), h[:,1].max(), h[:,-2].max()) > THRESHOLD/5:
                self.h = h = np.pad(h, 16)
                self.grid_min -= 16
                self._grid()

            # Y방향(행 간) 및 X방향(열 간) 비등방성 유량 계산 + 미세 경사 반영
            links = (
                (h[:-1], h[1:], self.mobility[:-1], self.mobility[1:],
                 self.pinning[:-1], self.pinning[1:], self.slope_y, self.wettable[:-1] & self.wettable[1:]),
                (h[:,:-1], h[:,1:], self.mobility[:,:-1], self.mobility[:,1:],
                 self.pinning[:,:-1], self.pinning[:,1:], self.slope_x, self.wettable[:,:-1] & self.wettable[:,1:])
            )
            for a, b, ca, cb, pa, pb, slope_bias, supported in links:
                wet_pair = (a > THRESHOLD * 0.5) | (b > THRESHOLD * 0.5)
                delta = (a - b) + slope_bias * wet_pair
                pin = 0.5 * (pa + pb)
                gradient = np.sign(delta) * np.maximum(np.abs(delta) - pin, 0)
                flux = supported * gradient * (ca + cb) * 0.5 * np.clip(np.maximum(a, b) / 0.001, 0.18, 1.35)
                # 음수 높이 방지 클램핑 (수치 안정성 보장)
                flux = np.clip(flux, -0.45 * b, 0.45 * a)
                a -= flux
                b += flux

        if self.cleaning and self.landed:
            x, y, radius, rate = self.cleaning
            self._clean_step(x, y, radius, rate * STEP)

    def _clean_step(self, x, y, radius, depth):
        origin_x, origin_y = self.grid_min * CELL
        rows, cols = self.h.shape
        i0 = max(0, math.floor((x-radius-origin_x)/CELL))
        j0 = max(0, math.floor((y-radius-origin_y)/CELL))
        i1 = min(cols, math.ceil((x+radius-origin_x)/CELL)+1)
        j1 = min(rows, math.ceil((y+radius-origin_y)/CELL)+1)
        if i0 >= i1 or j0 >= j1:
            return
        patch = np.s_[j0:j1, i0:i1]
        mask = (self.x[patch]-x)**2 + (self.y[patch]-y)**2 <= radius**2
        selected = self.h[patch]
        selected[mask] = np.maximum(0, selected[mask] - depth)

    def droplets(self):
        now = self.tick * STEP
        result = []
        for born, x, y, z, dx, dy in self.born:
            age = now - born
            fall_time = math.sqrt(max(0, 2 * (z - self.floor.z - IMPACT_OFFSET) / 9.81))
            progress = min(age / fall_time, 1) if fall_time else 1
            result.append((x + dx*progress, y + dy*progress, z - 4.905*age*age))
        return np.asarray(result, dtype=np.float32).reshape(-1, 3)

    def mesh(self):
        h, n = self.h, self.h.shape[1]
        y, x = np.nonzero(np.maximum.reduce((h[:-1,:-1],h[:-1,1:],h[1:,1:],h[1:,:-1])) >= THRESHOLD)
        if len(x) == 0:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0,), dtype=np.int32)
        corners = np.stack((y*n+x, y*n+x+1, (y+1)*n+x+1, (y+1)*n+x), axis=1)
        unique, ix = np.unique(corners, return_inverse=True)
        # Z-fighting 방지를 위해 바닥에서 0.8mm 띄움
        p = np.column_stack((self.x.ravel()[unique], self.y.ravel()[unique],
                             self.floor.z + 0.0008 + np.maximum(h.ravel()[unique]-THRESHOLD, 0)))
        quads = ix.reshape(-1, 4)
        edges = np.stack((quads, np.roll(quads, -1, axis=1)), axis=-1).reshape(-1, 2)
        edges, counts = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
        seam = edges[counts == 1]
        if len(seam):
            src, dst = np.concatenate((seam, seam[:, ::-1])).T
            degree = np.bincount(src, minlength=len(p))
            rim = degree == 2
            for _ in range(3):
                sums = np.column_stack([np.bincount(src, p[dst, i], minlength=len(p)) for i in (0, 1)])
                p[rim, :2] = 0.48 * p[rim, :2] + 0.26 * sums[rim]
        return p.astype("float32"), ix.ravel().astype("int32")


def define_chemical_asset(stage, path="/Spill", preset=None):
    """반투명 + 고반사 화학 폐액 USD 에셋 정의 (Replicator 시맨틱 라벨 포함)."""
    if preset is None:
        preset = CHEMICAL_PRESETS[0]
    tint = Gf.Vec3f(*preset["color"])

    root = UsdGeom.Xform.Define(stage, path).GetPrim()
    root.CreateAttribute("spill:leaking", Sdf.ValueTypeNames.Bool, custom=True).Set(False)
    root.CreateAttribute("spill:severity", Sdf.ValueTypeNames.Token, custom=True).Set("Medium")

    material = UsdShade.Material.Define(stage, path + "/LiquidMaterial")
    shader = UsdShade.Shader.Define(stage, path + "/LiquidMaterial/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tint)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(preset["opacity"]))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(preset["roughness"]))
    shader.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(float(preset["ior"]))
    shader.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(1.0)
    shader.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(0.01)
    shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")

    mesh = UsdGeom.Mesh.Define(stage, path + "/Puddle")
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([tint])
    mesh.CreateFaceVertexCountsAttr([])
    mesh.CreateFaceVertexIndicesAttr([])
    mesh.CreatePointsAttr([])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)

    # Replicator 자동 세그멘테이션 라벨링을 위한 Semantics 태그 부여
    puddle_prim = mesh.GetPrim()
    puddle_prim.CreateAttribute("semantics:labels:class", Sdf.ValueTypeNames.TokenArray).Set(["chemical_spill"])

    drops = UsdGeom.PointInstancer.Define(stage, path + "/Droplets")
    drops.CreatePositionsAttr([])
    drops.CreateProtoIndicesAttr([])
    prototype = UsdGeom.Sphere.Define(stage, path + "/Droplets/Prototypes/Drop")
    prototype.CreateRadiusAttr(DROP_R)
    prototype.CreateExtentAttr([(-DROP_R,)*3, (DROP_R,)*3])
    UsdShade.MaterialBindingAPI.Apply(prototype.GetPrim()).Bind(material)
    drops.CreatePrototypesRel().SetTargets([prototype.GetPath()])
    return root


def _extent(points):
    box = (points.min(axis=0), points.max(axis=0)) if len(points) else [(0, 0, 0)] * 2
    return [Gf.Vec3f(*(float(v) for v in p)) for p in box]


def _find_floor_cube(stage, floor_path=None):
    if floor_path:
        p = stage.GetPrimAtPath(floor_path)
        if p and p.IsA(UsdGeom.Cube):
            return p
    for candidate in ("/World/Floor/Slab", "/World/Floor"):
        p = stage.GetPrimAtPath(candidate)
        if p and p.IsA(UsdGeom.Cube):
            return p
    floor_root = stage.GetPrimAtPath("/World/Floor")
    if floor_root:
        for p in Usd.PrimRange(floor_root):
            if p.IsA(UsdGeom.Cube):
                return p
    raise ValueError("수평 Cube 형태의 바닥 프림(/World/Floor/Slab 등)을 찾지 못했습니다.")


class SpillControllerDR:
    def __init__(self, stage, path="/World/Spill", floor_path=None, seed=None):
        self.stage, self.path = stage, path
        self.root = stage.GetPrimAtPath(path)
        if not self.root or not self.root.GetChild("Puddle"):
            raise ValueError(f"Place Viscous_Spill_Chemical.usda at {path} first.")
        floor_prim = _find_floor_cube(stage, floor_path)
        self.floor = FloorSurface(floor_prim)
        self.mesh = UsdGeom.Mesh(self.root.GetChild("Puddle"))
        self.drops = UsdGeom.PointInstancer(self.root.GetChild("Droplets"))
        self.shader = UsdShade.Shader(self.root.GetPrimAtPath("LiquidMaterial/Surface"))
        self.model = IrregularSpillModel(self.floor, seed=seed)
        self.accumulator = 0.
        self.subscription = None
        self.draw()

    def randomize_liquid(self, preset_idx=None):
        """DR 촬영용: 폐액 색상/투명도/반사도를 무작위로 미세 변경."""
        p = CHEMICAL_PRESETS[preset_idx] if preset_idx is not None else random.choice(CHEMICAL_PRESETS)
        jitter = lambda v, d: max(0.01, min(0.95, v + random.uniform(-d, d)))
        c = Gf.Vec3f(jitter(p["color"][0], 0.02), jitter(p["color"][1], 0.02), jitter(p["color"][2], 0.02))
        op = max(0.08, min(0.22, p["opacity"] + random.uniform(-0.03, 0.03)))
        rg = max(0.015, min(0.06, p["roughness"] + random.uniform(-0.008, 0.012)))
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if self.shader:
                self.shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(c)
                self.shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(op))
                self.shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rg))
        return p["name"], op, rg

    def start(self, severity="Medium"):
        if severity not in RATES:
            raise ValueError(f"severity must be one of {tuple(RATES)}")
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.root.GetAttribute("spill:severity").Set(severity)
            self.root.GetAttribute("spill:leaking").Set(True)

    def resolve(self):
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.root.GetAttribute("spill:leaking").Set(False)

    def reset(self, seed=None, randomize_mat=True):
        """리셋할 때마다 새로운 시드로 전혀 다른 불규칙 모양으로 퍼짐."""
        self.resolve()
        self.model = IrregularSpillModel(self.floor, seed=seed)
        self.accumulator = 0.
        if randomize_mat:
            self.randomize_liquid()
        self.draw()

    def fast_forward(self, seconds=6.0, severity="Strong"):
        """DR 데이터 고속 촬영용: 실시간 대기 없이 즉시 N초 분량의 불규칙 웅덩이를 바닥에 생성."""
        self.model.emitter = UsdGeom.XformCache().GetLocalToWorldTransform(self.root).ExtractTranslation()
        self.model.leaking = True
        self.model.rate = RATES.get(severity, 50)
        total_steps = int(seconds / STEP)
        for i in range(total_steps):
            if i > int(total_steps * 0.75):
                self.model.leaking = False
            self.model.step()
        self.resolve()
        self.draw()

    def begin_cleaning(self, x, y, radius, depth_rate):
        self.model.cleaning = (x, y, radius, depth_rate)

    def end_cleaning(self):
        self.model.cleaning = None

    def draw(self):
        points, indices = self.model.mesh()
        drops = self.model.droplets()
        cache = UsdGeom.XformCache()
        for is_mesh, geom, values in ((True, self.mesh, points), (False, self.drops, drops)):
            if len(values):
                inverse = np.asarray(cache.GetLocalToWorldTransform(geom.GetPrim()).GetInverse())
                local = (values @ inverse[:3, :3] + inverse[3, :3]).astype(np.float32)
            else:
                local = values
            if is_mesh:
                points = local
            else:
                drops = local

        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
            self.mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(indices))
            self.mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(len(indices) // 4, 4))
            self.mesh.CreateExtentAttr().Set(_extent(points))
            n_size_normals = len(points)
            if n_size_normals:
                normals = np.tile(np.array([[0., 0., 1.]], dtype=np.float32), (n_size_normals, 1))
                self.mesh.CreateNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(normals))
                self.mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            self.drops.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(drops))
            self.drops.GetProtoIndicesAttr().Set(Vt.IntArray(len(drops), 0))
            box = _extent(drops)
            if len(drops):
                radius = Gf.Vec3f(DROP_R)
                box = [box[0] - radius, box[1] + radius]
            self.drops.CreateExtentAttr().Set(box)

    def advance(self, dt):
        self.model.leaking = bool(self.root.GetAttribute("spill:leaking").Get())
        self.model.rate = RATES.get(self.root.GetAttribute("spill:severity").Get(), 5)
        if self.model.leaking:
            self.model.emitter = UsdGeom.XformCache().GetLocalToWorldTransform(self.root).ExtractTranslation()
        if not (self.model.leaking or self.model.born or self.model.landed):
            return
        self.accumulator += dt
        steps = min(int((self.accumulator + 1e-12) / STEP), 25)
        self.accumulator -= steps * STEP
        for _ in range(steps):
            self.model.step()
        if steps and (self.model.tick // 5 != (self.model.tick - steps) // 5):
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
            self.subscription = stream.create_subscription_to_pop(update, name="Viscous Chemical Spill DR")
        return self

    def detach(self):
        self.subscription = None


def write_chemical_asset(directory):
    usd_path = Path(directory) / "Viscous_Spill_Chemical.usda"
    if usd_path.exists():
        usd_path.unlink()
    asset = Usd.Stage.CreateNew(str(usd_path))
    UsdGeom.SetStageMetersPerUnit(asset, 1)
    UsdGeom.SetStageUpAxis(asset, UsdGeom.Tokens.z)
    asset.SetDefaultPrim(define_chemical_asset(asset))
    asset.GetRootLayer().Save()
    return usd_path


def install(path="/World/Spill", floor_path=None, seed=None):
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open a USD stage first.")
    return SpillControllerDR(stage, path, floor_path, seed=seed).attach()
