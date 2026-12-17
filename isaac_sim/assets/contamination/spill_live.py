"""Continuous visual spill for an Isaac Sim review scene."""
import math
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt

RATES = {"Weak": 1, "Medium": 5, "Strong": 50}
STEP = 0.01
CELL = 0.006
DROP_R = 0.0035
PREVIEW_HEIGHT, IMPACT_OFFSET = 0.35, DROP_R
VOLUME = 4 * math.pi * DROP_R**3 / 3
THRESHOLD = 0.000055
GREEN = Gf.Vec3f(0.008, 0.034, 0.014)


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


class SpillModel:
    def __init__(self, floor):
        self.rate = 5
        self.floor = floor
        self.emitter = (0., 0., floor.z)
        self.grid_min = np.array([-32, -32])
        self.leaking = False
        self.cleaning = None
        self.tick = 0
        self.emitted = self.landed = 0
        self.born = []
        self.rng = np.random.default_rng(410)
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
        self.mobility = 0.067 + 0.022*np.sin(self.x*41+self.y*27) + 0.015*np.cos(self.y*63-self.x*22)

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
        # At the edge a rounded sample can fall outside the floor; use the nearest supported cell.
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
                    dx, dy = self.rng.normal(0, .013, 2)
                    self.born.append((now, x, y, z, dx, dy))
                    self.emitted += 1
        else:
            self._amount = 0
        # A lower emission can land before an older drop from a higher elevation.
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
            links = ((h[:-1], h[1:], self.mobility[:-1], self.mobility[1:], self.wettable[:-1] & self.wettable[1:]),
                     (h[:,:-1], h[:,1:], self.mobility[:,:-1], self.mobility[:,1:], self.wettable[:,:-1] & self.wettable[:,1:]))
            for a,b,ca,cb,supported in links:
                delta = a-b
                # Resist flow across tiny height differences so residual puddles can settle.
                gradient = np.sign(delta)*np.maximum(np.abs(delta)-.000012,0)
                flux = supported*gradient*(ca+cb)*.5*np.clip(np.maximum(a,b)/.001,.18,1.4)
                a -= flux
                b += flux

        if self.cleaning and self.landed:
            if len(self.cleaning) == 6:
                x, y, length, width, yaw, rate = self.cleaning
                self._clean_head_step(x, y, length, width, yaw, rate * STEP)
            else:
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

    def _clean_head_step(self, x, y, length, width, yaw, depth):
        """Remove depth only under the rotated rectangular head (world m)."""
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self.x - x, self.y - y
        u, v = c*dx + s*dy, -s*dx + c*dy
        mask = (np.abs(u) <= length/2) & (np.abs(v) <= width/2)
        self.h[mask] = np.maximum(0, self.h[mask] - depth)

    def droplets(self):
        now = self.tick * STEP
        result = []
        for born, x, y, z, dx, dy in self.born:
            age = now - born
            fall_time = math.sqrt(max(0, 2 * (z - self.floor.z - IMPACT_OFFSET) / 9.81))
            progress = min(age / fall_time, 1) if fall_time else 1
            result.append((x + dx*progress, y + dy*progress, z - 4.905*age*age))
        return np.asarray(result,dtype=np.float32).reshape(-1,3)

    def mesh(self):
        h, n = self.h, self.h.shape[1]
        y, x = np.nonzero(np.maximum.reduce((h[:-1,:-1],h[:-1,1:],h[1:,1:],h[1:,:-1])) >= THRESHOLD)
        corners = np.stack((y*n+x,y*n+x+1,(y+1)*n+x+1,(y+1)*n+x),axis=1)
        unique, ix = np.unique(corners,return_inverse=True)
        p = np.column_stack((self.x.ravel()[unique],self.y.ravel()[unique],
                             self.floor.z + .00015 + np.maximum(h.ravel()[unique]-THRESHOLD,0)))
        quads = ix.reshape(-1,4)
        edges = np.stack((quads,np.roll(quads,-1,axis=1)),axis=-1).reshape(-1,2)
        edges, counts = np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
        seam = edges[counts==1]
        src,dst = np.concatenate((seam,seam[:,::-1])).T
        degree = np.bincount(src,minlength=len(p))
        rim = degree==2
        for _ in range(3):
            sums = np.column_stack([np.bincount(src,p[dst,i],minlength=len(p)) for i in (0,1)])
            p[rim,:2] = .48*p[rim,:2]+.26*sums[rim]
        return p.astype('float32'), ix.ravel().astype('int32')


def define(stage, path="/Spill"):
    root = UsdGeom.Xform.Define(stage,path).GetPrim()
    root.CreateAttribute("spill:leaking",Sdf.ValueTypeNames.Bool,custom=True).Set(False)
    root.CreateAttribute("spill:severity",Sdf.ValueTypeNames.Token,custom=True).Set("Medium")
    material = UsdShade.Material.Define(stage,path+"/LiquidMaterial")
    shader = UsdShade.Shader.Define(stage,path+"/LiquidMaterial/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(GREEN)
    for key,value in (("metallic",0),("roughness",.16),("ior",1.46),("clearcoat",.32),("clearcoatRoughness",.13)):
        shader.CreateInput(key,Sdf.ValueTypeNames.Float).Set(value)
    shader.CreateOutput("surface",Sdf.ValueTypeNames.Token)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
    mesh = UsdGeom.Mesh.Define(stage,path+"/Puddle")
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateDisplayColorAttr([GREEN])
    mesh.CreateFaceVertexCountsAttr([])
    mesh.CreateFaceVertexIndicesAttr([])
    mesh.CreatePointsAttr([])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    drops = UsdGeom.PointInstancer.Define(stage,path+"/Droplets")
    drops.CreatePositionsAttr([])
    drops.CreateProtoIndicesAttr([])
    prototype = UsdGeom.Sphere.Define(stage,path+"/Droplets/Prototypes/Drop")
    prototype.CreateRadiusAttr(DROP_R)
    prototype.CreateExtentAttr([(-DROP_R,)*3,(DROP_R,)*3])
    UsdShade.MaterialBindingAPI.Apply(prototype.GetPrim()).Bind(material)
    drops.CreatePrototypesRel().SetTargets([prototype.GetPath()])
    return root


def _extent(points):
    box = (points.min(axis=0), points.max(axis=0)) if len(points) else [(0,0,0)]*2
    return [Gf.Vec3f(*(float(v) for v in p)) for p in box]


class SpillController:
    def __init__(self, stage, path="/World/Spill", floor_path=None):
        self.stage, self.path = stage, path
        self.root = stage.GetPrimAtPath(path)
        if not self.root or not self.root.GetChild("Puddle"):
            raise ValueError(f"Place the spill asset at {path} first.")
        if floor_path is None:
            slab = stage.GetPrimAtPath("/World/Floor/Slab")
            floor_path = "/World/Floor/Slab" if slab else "/World/Floor"
        self.floor = FloorSurface(stage.GetPrimAtPath(floor_path))
        self.mesh = UsdGeom.Mesh(self.root.GetChild("Puddle"))
        self.drops = UsdGeom.PointInstancer(self.root.GetChild("Droplets"))
        self.model = SpillModel(self.floor)
        self.accumulator = 0.
        self.subscription = None
        self.draw()

    def start(self, severity="Medium"):
        if severity not in RATES:
            raise ValueError(f"severity must be one of {tuple(RATES)}")
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
            self.root.GetAttribute("spill:severity").Set(severity)
            self.root.GetAttribute("spill:leaking").Set(True)

    def resolve(self):
        """Stop new drops. In-flight drops still land, and the puddle remains."""
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
            self.root.GetAttribute("spill:leaking").Set(False)

    def reset(self):
        self.resolve()
        self.model = SpillModel(self.floor)
        self.accumulator = 0.
        self.draw()

    def begin_cleaning(self, x, y, radius, depth_rate):
        """Set nozzle world XY and radius (m), and removal depth per second (m/s)."""
        if (not all(math.isfinite(v) for v in (x, y, radius, depth_rate))
                or radius <= 0 or depth_rate <= 0):
            raise ValueError("Use finite coordinates, radius > 0, and depth_rate > 0.")
        self.model.cleaning = (x, y, radius, depth_rate)

    def begin_head_cleaning(self, x, y, length, width, yaw, depth_rate):
        """Set rectangular nozzle footprint (m), world yaw (rad), depth rate (m/s)."""
        if (not all(math.isfinite(v) for v in (x, y, length, width, yaw, depth_rate))
                or min(length, width, depth_rate) <= 0):
            raise ValueError("Use finite head coordinates, positive dimensions and depth rate.")
        self.model.cleaning = (x, y, length, width, yaw, depth_rate)

    def end_cleaning(self):
        """Stop removing liquid at the nozzle's last location."""
        self.model.cleaning = None

    def draw(self):
        points, indices = self.model.mesh()
        drops = self.model.droplets()
        # The referenced geometry is under the movable source, so store its world
        # positions in each child prim's current local coordinates.
        cache = UsdGeom.XformCache()
        for geom, values in ((self.mesh, points), (self.drops, drops)):
            inverse = np.asarray(cache.GetLocalToWorldTransform(geom.GetPrim()).GetInverse())
            local = (values @ inverse[:3,:3] + inverse[3,:3]).astype(np.float32)
            if geom == self.mesh:
                points = local
            else:
                drops = local
        # Author transient preview geometry in the session layer.
        with Usd.EditContext(self.stage,self.stage.GetSessionLayer()):
            self.mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
            self.mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(indices))
            self.mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(len(indices)//4,4))
            self.mesh.CreateExtentAttr().Set(_extent(points))
            self.drops.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(drops))
            self.drops.GetProtoIndicesAttr().Set(Vt.IntArray(len(drops),0))
            box = _extent(drops)
            if len(drops):
                radius = Gf.Vec3f(DROP_R)
                box = [box[0]-radius,box[1]+radius]
            self.drops.CreateExtentAttr().Set(box)

    def advance(self, dt):
        self.model.leaking = bool(self.root.GetAttribute("spill:leaking").Get())
        self.model.rate = RATES.get(self.root.GetAttribute("spill:severity").Get(),5)
        if self.model.leaking:
            self.model.emitter = UsdGeom.XformCache().GetLocalToWorldTransform(self.root).ExtractTranslation()
        if not (self.model.leaking or self.model.born or self.model.landed):
            return
        self.accumulator += dt
        steps = min(int((self.accumulator+1e-12)/STEP), 25)
        self.accumulator -= steps*STEP
        for _ in range(steps):
            self.model.step()
        if steps and (self.model.tick//5 != (self.model.tick-steps)//5):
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
            self.subscription = stream.create_subscription_to_pop(update,name="Viscous Spill")
        return self

    def detach(self):
        self.subscription = None


def install(path="/World/Spill", floor_path=None):
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open a USD stage first.")
    return SpillController(stage,path,floor_path).attach()


def write_example(directory):
    asset = Usd.Stage.CreateNew(str(directory/"Viscous_Spill.usda"))
    UsdGeom.SetStageMetersPerUnit(asset,1)
    UsdGeom.SetStageUpAxis(asset,UsdGeom.Tokens.z)
    asset.SetDefaultPrim(define(asset))
    asset.GetRootLayer().Save()
    review = Usd.Stage.CreateNew(str(directory/"Contamination_Review.usda"))
    UsdGeom.SetStageMetersPerUnit(review,1)
    UsdGeom.SetStageUpAxis(review,UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(review,"/World").GetPrim()
    review.SetDefaultPrim(world)
    child = UsdGeom.Xform.Define(review,"/World/Spill").GetPrim()
    child.GetReferences().AddReference("./Viscous_Spill.usda")
    UsdGeom.Xformable(child).AddTranslateOp().Set(Gf.Vec3d(0,0,PREVIEW_HEIGHT))
    floor = UsdGeom.Cube.Define(review,"/World/Floor")
    floor.CreateSizeAttr(1)
    floor.AddTranslateOp().Set(Gf.Vec3d(0,0,-.03))
    floor.AddScaleOp().Set(Gf.Vec3f(8,8,.06))
    floor.CreateDisplayColorAttr([(.27,.29,.30)])
    for i,(loc,angles,intensity,width,height) in enumerate([
        ((-.45,.65,1.1),(15,25,20),105,1.35,.24),
        ((.6,-.55,1.25),(-27,-25,0),65,1,1)
    ]):
        light = UsdLux.RectLight.Define(review,"/World/Light_"+str(i))
        light.CreateIntensityAttr(intensity)
        light.CreateWidthAttr(width)
        light.CreateHeightAttr(height)
        light.AddTranslateOp().Set(Gf.Vec3d(*loc))
        light.AddRotateXYZOp().Set(Gf.Vec3f(*angles))
    camera = UsdGeom.Camera.Define(review,"/World/ReviewCamera")
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(.58,-1.,.64),
                                Gf.Vec3d(0,0,.12),Gf.Vec3d(0,0,1)).GetInverse())
    review.GetRootLayer().Save()


if __name__ == "__main__":
    write_example(Path(__file__).parent)
