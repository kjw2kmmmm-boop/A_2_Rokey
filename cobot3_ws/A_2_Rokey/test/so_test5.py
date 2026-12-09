"""Isaac Sim 5.1.0: PBD + 격자 웅덩이 경량화 실험. isaac_python so_test5.py"""
from isaacsim import SimulationApp
app = SimulationApp({'headless': False})

import math
import numpy as np
import traceback
import time
import omni.usd
import omni.timeline
import carb
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, UsdLux, UsdShade, Vt
from omni.physx.scripts import particleUtils, physicsUtils
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.core.simulation_manager import SimulationManager

# 초기 실험값: 실제 물/윤활유 물성 보정값이 아님.
MAX_PARTICLES = 3000  # 종류별 누적 공급량 (기존 테스트와 동일)
ACTIVE_LIMITS = (200, 800, 800)
GRID = 0.01
N = 200
SURFACE_DT = 0.1
SETTLE_Z = 0.025
SETTLE_SPEED = 0.25
MIN_AGE = 0.45
PARTICLE_VOLUME = 0.005 ** 3  # 격자 표현용 근사 부피 [m³]
SPACING = 0.005
HEIGHT = 0.5
PHYSICS_HZ = 120
RENDER_HZ = 30
USE_ISOSURFACE = False  # 활성 입자만 표시; 웅덩이는 별도 Mesh
# (이름, X 위치, 방출 주기[s], 회당 입자 수, PBD 점성, 색상)
CASES = [
    ('A_Droplet', -2.2, 1.0, 100, 0.001, (0.12, 0.45, 0.95)),
    ('B_Stream', 0.0, 0.1, 30, 0.001, (0.12, 0.45, 0.95)),
    ('C_Viscous', 2.2, 0.1, 30, 0.05, (0.75, 0.35, 0.06)),
]


def box(stage, path, center, dimensions, color):
    obj = UsdGeom.Cube.Define(stage, path)
    obj.CreateSizeAttr(1.0)
    obj.AddTranslateOp().Set(Gf.Vec3d(*center))
    obj.AddScaleOp().Set(Gf.Vec3f(*dimensions))
    obj.CreateDisplayColorAttr().Set([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(obj.GetPrim())


def render_material(stage, path, color):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + '/Shader')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.16)
    shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return mat


def setup(stage):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    api = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    api.CreateEnableGPUDynamicsAttr(True)
    api.CreateBroadphaseTypeAttr('GPU')
    api.CreateTimeStepsPerSecondAttr(PHYSICS_HZ)
    SimulationManager.enable_gpu_dynamics(flag=True)
    # USD 위치/속도 동기화: 실행 중 입자 추가 시 필요한 상태 출력.
    settings = carb.settings.get_settings()
    settings.set_bool('/physics/updateToUsd', True)
    settings.set_bool('/physics/updateParticlesToUsd', True)
    settings.set_bool('/physics/updateVelocitiesToUsd', True)
    light = UsdLux.DistantLight.Define(stage, '/World/Light')
    light.CreateIntensityAttr(2500)
    UsdGeom.Xformable(light).AddRotateXYZOp().Set(Gf.Vec3f(30, -35, 0))
    dome = UsdLux.DomeLight.Define(stage, '/World/Fill')
    dome.CreateIntensityAttr(450)
    emitters = []
    for idx, (name, x, interval, batch, viscosity, color) in enumerate(CASES):
        base = '/World/' + name
        UsdGeom.Xform.Define(stage, base)
        box(stage, base+'/Floor', (x, 0, -0.025), (2, 2, .05), (.32,.35,.38))
        # 가장자리의 낮은 턱: 바닥 밖으로 입자가 떨어지는 것을 방지.
        for k, center, size in [
            ('Left', (x-1,0,.04), (.04,2,.08)), ('Right',(x+1,0,.04),(.04,2,.08)),
            ('Front',(x,-1,.04),(2,.04,.08)), ('Back',(x,1,.04),(2,.04,.08))]:
            box(stage, base+'/'+k, center, size, (.24,.26,.28))
        system_path = Sdf.Path(base+'/ParticleSystem')
        system = PhysxSchema.PhysxParticleSystem.Define(stage, system_path)
        system.CreateSimulationOwnerRel().SetTargets([scene.GetPath()])
        system.CreateParticleContactOffsetAttr( SPACING / (2*0.99*0.6))
        system.CreateSolverPositionIterationCountAttr(4)
        material_path = Sdf.Path(base+'/PhysicsMaterial')
        particleUtils.add_pbd_particle_material(stage, material_path, density=1000.0,
            viscosity=viscosity, cohesion=0.01, surface_tension=0.0074, friction=0.1)
        physicsUtils.add_physics_material_to_prim(stage, system.GetPrim(), material_path)
        visual = render_material(stage, base+'/VisualMaterial', color)
        UsdShade.MaterialBindingAPI.Apply(system.GetPrim()).Bind(visual)
        if USE_ISOSURFACE:
            particleUtils.add_physx_particle_isosurface(stage, system_path)
        emitters.append(dict(base=base, x=x, interval=interval, batch=batch, color=color,
                             system=system_path, visual=visual, total=0, next=0.0,
                             active=[], cap=ACTIVE_LIMITS[idx], collected=0,
                             grid=np.zeros((N,N), dtype=np.float64),
                             spread=0.18 if idx<2 else 0.025,
                             mesh=make_puddle(stage,base,visual), peak=0))
    set_camera_view(eye=[0,-5.5,3.8], target=[0,0,.12])
    return emitters, api


def emit(stage, e, t=0.0):
    count = min(e['batch'], MAX_PARTICLES-e['total'])
    if sum(b[2] for b in e['active']) + count > e['cap']:
        return False
    if count <= 0:
        return False
    # 구형에 가까운 격자 묶음: 중첩 없이 입자 생성.
    side = math.ceil(count**(1/3))
    coords = [(i-(side-1)/2,j-(side-1)/2,k-(side-1)/2)
              for i in range(side) for j in range(side) for k in range(side)]
    coords.sort(key=lambda p: sum(v*v for v in p))
    new = [Gf.Vec3f(e['x']+i*SPACING,j*SPACING,HEIGHT+k*SPACING) for i,j,k in coords[:count]]
    velocities = [Gf.Vec3f(0,0,-0.15)]*count
    # 방출 묶음별 Points를 생성: 기존 유체의 위치/속도를 덮어쓰지 않는다.
    # 같은 ParticleSystem에 속하는 세트 간에는 유체 상호작용을 유지한다.
    path = Sdf.Path(e['base']+'/Batch_%05d' % e['total'])
    particleUtils.add_physx_particleset_points(stage, path, new, velocities,
        [SPACING]*count, e['system'], True, True, 0, 0.0, 1000.0)
    points = UsdGeom.Points.Get(stage, path)
    points.CreateDisplayColorAttr().Set([Gf.Vec3f(*e['color'])])
    UsdShade.MaterialBindingAPI.Apply(points.GetPrim()).Bind(e['visual'])
    e['total'] += count
    e['active'].append((path,t,count))
    e['peak']=max(e['peak'],sum(b[2] for b in e['active']))
    return True



def make_puddle(stage, base, material):
    mesh = UsdGeom.Mesh.Define(stage, base+'/Puddle')
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreatePointsAttr([])
    mesh.CreateFaceVertexCountsAttr([])
    mesh.CreateFaceVertexIndicesAttr([])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


def collect(stage, e, t):
    # 묶음 단위 회수: 활성 입자 배열을 실행 중 직접 덮어쓰지 않는다.
    # 모든 입자가 바닥 근처에 있고 충분히 느려졌을 때만 전환.
    remaining=[]
    for path,born,count in e['active']:
        if t-born < MIN_AGE:
            remaining.append((path,born,count)); continue
        pts=UsdGeom.Points.Get(stage,path)
        p=np.asarray(pts.GetPointsAttr().Get(),dtype=float)
        v=np.asarray(pts.GetVelocitiesAttr().Get(),dtype=float)
        if p.shape!=(count,3) or v.shape!=(count,3) or not np.isfinite(p).all() or not np.isfinite(v).all():
            remaining.append((path,born,count)); continue
        if np.max(p[:,2])>SETTLE_Z or np.min(p[:,2]) < -0.03 or np.max(np.linalg.norm(v,axis=1))>SETTLE_SPEED:
            remaining.append((path,born,count)); continue
        ix=np.clip(np.floor((p[:,0]-e['x']+1)/GRID).astype(int),0,N-1)
        iy=np.clip(np.floor((p[:,1]+1)/GRID).astype(int),0,N-1)
        # 실제 위치로 회수량을 적산. 제거 성공 시에만 격자에 반영.
        if not stage.RemovePrim(path):
            remaining.append((path,born,count)); continue
        np.add.at(e['grid'],(iy,ix),PARTICLE_VOLUME)
        e['collected']+=count
    e['active']=remaining


def diffuse(g, alpha):
    # 경계 무유출, 보존형 4방향 확산. 물성 보정된 유체 방정식은 아님.
    dx=alpha*(g[:,1:]-g[:,:-1]); dy=alpha*(g[1:,:]-g[:-1,:])
    g[:,:-1]+=dx; g[:,1:]-=dx
    g[:-1,:]+=dy; g[1:,:]-=dy


def update_surface(e):
    g=e['grid']
    if not g.any(): return
    for _ in range(2): diffuse(g,e['spread'])
    # 젖은 셀만 표면 생성; 공유 정점으로 균일한 표면, 가장자리는 완만하게 낮춤.
    h=g/(GRID*GRID)
    wet=h>0.00005
    ys,xs=np.nonzero(wet)
    if not len(xs): return
    corners=np.pad(h,1)
    vh=(corners[:-1,:-1]+corners[1:,:-1]+corners[:-1,1:]+corners[1:,1:])/4
    verts=[]; faces=[]; lookup={}
    for y,x in zip(ys,xs):
        for j,i in ((y,x),(y,x+1),(y+1,x+1),(y+1,x)):
            key=(int(j),int(i))
            if key not in lookup:
                lookup[key]=len(verts)
                verts.append(Gf.Vec3f(e['x']-1+i*GRID,-1+j*GRID,0.0006+float(vh[j,i])))
            faces.append(lookup[key])
    mesh=e['mesh']
    mesh.GetPointsAttr().Set(Vt.Vec3fArray(verts))
    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray([4]*len(xs)))
    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(faces))
    mesh.CreateExtentAttr().Set(UsdGeom.PointBased.ComputeExtent(Vt.Vec3fArray(verts)))


def main():
    context = omni.usd.get_context()
    context.new_stage()
    app.update()
    stage = context.get_stage()
    emitters, api = setup(stage)
    # 첫 세트는 재생 전에 생성하여 물리 시스템 초기화.
    for e in emitters:
        emit(stage,e)
        e['next'] = e['interval']
    app.update()
    print('GPU dynamics:', api.GetEnableGPUDynamicsAttr().Get(), flush=True)
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_time_codes_per_second(RENDER_HZ)
    timeline.set_end_time(3600.0)
    timeline.play()
    last_report = -1
    next_surface=0.0
    start_wall=time.monotonic()
    frames=0
    while app.is_running():
        app.update()
        if not timeline.is_playing():
            continue
        t = timeline.get_current_time()
        frames+=1
        if t+1e-6>=next_surface:
            for e in emitters:
                collect(stage,e,t)
                update_surface(e)
            next_surface=t+SURFACE_DT
        for e in emitters:
            if t + 1e-6 >= e['next'] and e['total'] < MAX_PARTICLES:
                if emit(stage,e,t):
                    e['next'] = t+e['interval']
        if int(t)//2 != last_report:
            last_report = int(t)//2
            elapsed=max(time.monotonic()-start_wall,1e-6)
            print(f'sim {t:.2f}s | RTF {t/elapsed:.2f} | update/s {frames/elapsed:.1f}',flush=True)
            for e in emitters:
                active=sum(b[2] for b in e['active'])
                assert e['total']==active+e['collected']
                print(f" {e['base'].split('/')[-1]}: emitted={e['total']} active={active}/{e['cap']} collected={e['collected']} peak={e['peak']} puddle={e['grid'].sum()*1e6:.3f}mL",flush=True)
    timeline.stop()


try:
    main()
except Exception:
    traceback.print_exc()
    raise
finally:
    app.close()
