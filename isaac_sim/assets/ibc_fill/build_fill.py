from math import cos, pi, sin, sqrt
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

FPS = 30
DURATION = 90
RATE = 500
TARGET = 900
EMPTY_MASS = 60.0
DENSITY = 1.08
BOTTOM = 0.17
HEIGHT = 0.80
INLET = 1.267
SOURCE = INLET + 0.055
HOLD = 2


def setup(stage, root):
    stage.SetDefaultPrim(root)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode((DURATION + HOLD) * FPS)
    stage.SetFramesPerSecond(FPS)
    stage.SetTimeCodesPerSecond(FPS)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)


def liquid_material(stage, path):
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set((0.016, 0.095, 0.047))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.22)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def rounded_ring(z):
    points = []
    for corner in range(4):
        angle = corner * pi / 2
        center_x = 0.395 if corner in (0, 3) else -0.395
        center_y = 0.255 if corner in (0, 1) else -0.255
        for step in range(7):
            theta = angle + step * pi / 12
            points.append(Gf.Vec3f(center_x + 0.078*cos(theta), center_y + 0.078*sin(theta), z))
    return points


def make_fill():
    stage = Usd.Stage.CreateNew("IBC_Fill_900L_90s.usd")
    root = UsdGeom.Xform.Define(stage, "/Fill")
    prim = root.GetPrim()
    setup(stage, prim)
    for name, kind, value in [
        ("nominalCapacityLiters", Sdf.ValueTypeNames.Double, 1000),
        ("targetLiters", Sdf.ValueTypeNames.Double, TARGET),
        ("flowLitersPerSecond", Sdf.ValueTypeNames.Double, TARGET / DURATION),
        ("emptyMassKg", Sdf.ValueTypeNames.Double, EMPTY_MASS),
        ("fluidDensityKgPerLiter", Sdf.ValueTypeNames.Double, DENSITY),
        ("durationSeconds", Sdf.ValueTypeNames.Double, DURATION),
        ("visualParticlesPerSecond", Sdf.ValueTypeNames.Int, RATE),
    ]:
        prim.CreateAttribute("fill:" + name, kind).Set(value)
    volume = prim.CreateAttribute("fill:volumeLiters", Sdf.ValueTypeNames.Double)
    complete = prim.CreateAttribute("fill:complete", Sdf.ValueTypeNames.Bool)
    for frame, liters, done in [(0, 0, False), (DURATION * FPS, TARGET, True)]:
        volume.Set(liters, frame)
        complete.Set(done, frame)
    volume.Set(0)
    complete.Set(False)

    material = liquid_material(stage, "/Fill/LiquidMaterial")
    mesh = UsdGeom.Mesh.Define(stage, "/Fill/Liquid")
    count = len(rounded_ring(0))
    indices = list(reversed(range(count))) + list(range(count, 2 * count))
    for index in range(count):
        next_index = (index + 1) % count
        indices.extend([index, next_index, next_index + count, index + count])
    mesh.CreateFaceVertexCountsAttr([count, count] + [4] * count)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    mesh.CreateVisibilityAttr().Set("invisible", 0)
    mesh.GetVisibilityAttr().Set("inherited", 1)
    for frame, z in [(0, BOTTOM), (FPS * DURATION, BOTTOM + HEIGHT)]:
        mesh.CreatePointsAttr().Set(rounded_ring(BOTTOM) + rounded_ring(z), frame)
        mesh.CreateExtentAttr().Set([(-0.473, -0.333, BOTTOM), (0.473, 0.333, z)], frame)

    streams = {}
    for name in ("JetAboveInlet", "JetInsideTank"):
        stream = UsdGeom.Points.Define(stage, "/Fill/" + name)
        stream.CreateWidthsAttr().Set([0.010])
        stream.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        stream.CreateDisplayColorAttr([(0.055, 0.23, 0.11)])
        UsdShade.MaterialBindingAPI.Apply(stream.GetPrim()).Bind(material)
        streams[name] = stream.CreatePointsAttr()
    for frame in range((DURATION + 1) * FPS + 1):
        t = frame / FPS
        surface = BOTTOM + HEIGHT * min(t / DURATION, 1)
        above_list, inside_list = [], []
        first = max(0, int((t - 0.5) * RATE))
        last = min(int(t * RATE), DURATION * RATE - 1)
        for birth in range(first, last + 1):
            age = t - birth / RATE
            z = SOURCE - 0.55 * age - 4.905 * age ** 2
            if z - 0.005 <= surface:
                continue
            phase = birth * 2.39996323
            radius = 0.014 * sqrt(((birth * 17) % 97) / 96)
            point = Gf.Vec3f(radius * cos(phase), radius * sin(phase), z)
            (above_list if z >= INLET else inside_list).append(point)
        streams["JetAboveInlet"].Set(Vt.Vec3fArray(above_list), frame)
        streams["JetInsideTank"].Set(Vt.Vec3fArray(inside_list), frame)
    stage.GetRootLayer().Save()


def make_review():
    stage = Usd.Stage.CreateNew("IBC_Fill_Review.usda")
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    setup(stage, world)
    ibc = stage.DefinePrim("/World/IBC", "Xform")
    ibc.GetReferences().AddReference("../solvent_facility/assets/ibc/ibc_pallet_preview.usda")
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    physics = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    physics.CreateGravityDirectionAttr((0, 0, -1))
    physics.CreateGravityMagnitudeAttr(9.81)
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1)
    floor.AddTranslateOp().Set((0, 0, -0.05))
    floor.AddScaleOp().Set((5, 5, 0.10))
    floor.CreateDisplayColorAttr([(0.62, 0.62, 0.62)])
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(ibc).CreateRigidBodyEnabledAttr(True)
    mass = UsdPhysics.MassAPI.Apply(ibc).CreateMassAttr()
    mass.Set(EMPTY_MASS)
    mass.Set(EMPTY_MASS, 0)
    mass.Set(EMPTY_MASS + DENSITY * TARGET, DURATION * FPS)
    fill = stage.DefinePrim("/World/IBC/Fill", "Xform")
    fill.GetReferences().AddReference("./IBC_Fill_900L_90s.usd")
    variants = world.GetVariantSets().AddVariantSet("IBC_View")
    bottle = stage.GetPrimAtPath("/World/IBC/ibc_tank/Looks/IBCWhite/Surface")
    for name, opacity in [("Operation", 1.0), ("Inspection", 0.16)]:
        variants.AddVariant(name)
        variants.SetVariantSelection(name)
        with variants.GetVariantEditContext():
            bottle.GetAttribute("inputs:opacity").Set(opacity)
            if name == "Operation":
                for item in ("Liquid", "JetInsideTank"):
                    stage.GetPrimAtPath("/World/IBC/Fill/" + item).CreateAttribute(
                        "visibility", Sdf.ValueTypeNames.Token
                    ).Set("invisible", 0)
                    if item == "Liquid":
                        stage.GetPrimAtPath("/World/IBC/Fill/Liquid").GetAttribute(
                            "visibility"
                        ).Set("invisible", 1)
    variants.SetVariantSelection("Inspection")
    light = UsdLux.DomeLight.Define(stage, "/World/Light")
    light.CreateIntensityAttr(550)
    camera = UsdGeom.Camera.Define(stage, "/World/ReviewCamera")
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(2.5, 2.8, 1.85), Gf.Vec3d(0, 0, 0.62), Gf.Vec3d(0, 0, 1))
    camera.AddTransformOp().Set(view.GetInverse())
    stage.GetRootLayer().Save()


make_fill()
make_review()
