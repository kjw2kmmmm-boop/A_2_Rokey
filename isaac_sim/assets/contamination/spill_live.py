"""Continuous visual spill for an Isaac Sim review scene."""
import math
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt

RATES = {"Weak": 1, "Medium": 5, "Strong": 50}
STEP = 0.01
CELL = 0.006
DROP_R = 0.0035
EMITTER_Z, IMPACT_Z = 0.35, 0.004
VOLUME = 4 * math.pi * DROP_R**3 / 3
THRESHOLD = 0.000055
GREEN = Gf.Vec3f(0.008, 0.034, 0.014)


class SpillModel:
    def __init__(self):
        self.rate = 5
        self.emitter_height = EMITTER_Z
        self.leaking = False
        self.tick = 0
        self.emitted = self.landed = 0
        self.born = []
        self.rng = np.random.default_rng(410)
        self.h = np.zeros((65, 65))
        self._amount = 0
        self._grid()

    def _grid(self):
        xy = (np.arange(self.h.shape[0]) - self.h.shape[0] // 2) * CELL
        self.x, self.y = np.meshgrid(xy, xy)
        self.mobility = 0.067 + 0.022*np.sin(self.x*41+self.y*27) + 0.015*np.cos(self.y*63-self.x*22)

    def step(self):
        self.tick += 1
        now = self.tick * STEP
        if self.leaking:
            self._amount += self.rate
            if self._amount >= 100:
                self._amount -= 100
                x, y = self.rng.normal(0, .013, 2)
                self.born.append((now, x, y, self.emitter_height))
                self.emitted += 1
        else:
            self._amount = 0
        # A lower emission can land before an older drop from a higher elevation.
        airborne = []
        for born, x, y, height in self.born:
            if height - 4.905 * (now - born)**2 > IMPACT_Z:
                airborne.append((born, x, y, height))
                continue
            i, j = np.rint(np.asarray((x, y)) / CELL).astype(int) + self.h.shape[0] // 2
            self.h[j, i] += VOLUME / (CELL * CELL)
            self.landed += 1
        self.born = airborne
        if self.tick % 2 == 0 and self.landed:
            h = self.h
            if max(h[1].max(), h[-2].max(), h[:,1].max(), h[:,-2].max()) > THRESHOLD/5:
                self.h = h = np.pad(h, 16)
                self._grid()
            links = ((h[:-1], h[1:], self.mobility[:-1], self.mobility[1:]),
                     (h[:,:-1], h[:,1:], self.mobility[:,:-1], self.mobility[:,1:]))
            for a,b,ca,cb in links:
                delta = a-b
                # Resist flow across tiny height differences so residual puddles can settle.
                gradient = np.sign(delta)*np.maximum(np.abs(delta)-.000012,0)
                flux = gradient*(ca+cb)*.5*np.clip(np.maximum(a,b)/.001,.18,1.4)
                a -= flux
                b += flux

    def droplets(self):
        now = self.tick * STEP
        result = []
        for born, x, y, height in self.born:
            age = now - born
            fall_time = math.sqrt(2 * (height - IMPACT_Z) / 9.81)
            progress = min(age / fall_time, 1) if fall_time else 1
            result.append((x * progress, y * progress, height - 4.905*age*age))
        return np.asarray(result,dtype=np.float32).reshape(-1,3)

    def mesh(self):
        h, n = self.h, self.h.shape[0]
        y, x = np.nonzero(np.maximum.reduce((h[:-1,:-1],h[:-1,1:],h[1:,1:],h[1:,:-1])) >= THRESHOLD)
        corners = np.stack((y*n+x,y*n+x+1,(y+1)*n+x+1,(y+1)*n+x),axis=1)
        unique, ix = np.unique(corners,return_inverse=True)
        p = np.column_stack((self.x.ravel()[unique],self.y.ravel()[unique],
                             .00015 + np.maximum(h.ravel()[unique]-THRESHOLD,0)))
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
    emitter = UsdGeom.Xform.Define(stage,path+"/Emitter")
    emitter.AddTranslateOp().Set(Gf.Vec3d(0,0,EMITTER_Z))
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
    def __init__(self, stage, path="/World/Spill"):
        self.stage, self.path = stage, path
        self.root = stage.GetPrimAtPath(path)
        if not self.root or not self.root.GetChild("Puddle"):
            raise ValueError(f"Place the spill asset at {path} first.")
        self.emitter = UsdGeom.Xformable(self.root.GetChild("Emitter"))
        if not self.emitter:
            raise ValueError(f"Spill asset at {path} must contain an Emitter Xform.")
        self.mesh = UsdGeom.Mesh(self.root.GetChild("Puddle"))
        self.drops = UsdGeom.PointInstancer(self.root.GetChild("Droplets"))
        self.model = SpillModel()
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
        self.model = SpillModel()
        self.accumulator = 0.
        self.draw()

    def draw(self):
        points, indices = self.model.mesh()
        drops = self.model.droplets()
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
            local_height = self.emitter.GetLocalTransformation().ExtractTranslation()[2]
            self.model.emitter_height = max(IMPACT_Z, local_height)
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


def install(path="/World/Spill"):
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open a USD stage first.")
    return SpillController(stage,path).attach()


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
