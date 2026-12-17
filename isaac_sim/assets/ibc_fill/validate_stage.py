"""Run with Isaac Sim's Python/Script Editor; no simulation starts."""
from pxr import Usd, UsdGeom, UsdPhysics, Gf
import omni.usd
stage=omni.usd.get_context().get_stage()
base='/World/IBC'; assert stage.GetPrimAtPath(base+'/Base').HasAPI(UsdPhysics.ArticulationRootAPI)
cache=UsdGeom.XformCache(Usd.TimeCode(0))
for name,axis in [('TopHandle','X'),('BottomHandle','Z')]:
    path=base+'/Joints/'+name+'Joint'; j=UsdPhysics.RevoluteJoint.Get(stage,path); assert j and j.GetAxisAttr().Get()==axis
    b0=stage.GetPrimAtPath(j.GetBody0Rel().GetTargets()[0]);b1=stage.GetPrimAtPath(j.GetBody1Rel().GetTargets()[0]);assert b0.HasAPI(UsdPhysics.RigidBodyAPI) and b1.HasAPI(UsdPhysics.RigidBodyAPI)
    a0=cache.GetLocalToWorldTransform(b0).Transform(Gf.Vec3d(j.GetLocalPos0Attr().Get()));a1=cache.GetLocalToWorldTransform(b1).Transform(Gf.Vec3d(j.GetLocalPos1Attr().Get())); assert (a0-a1).GetLength()<1e-5,(path,a0,a1)
    assert 'PhysxJointAxisAPI:angular' in j.GetPrim().GetAppliedSchemas(),j.GetPrim().GetAppliedSchemas()
    print(name,'anchor',a0,'limits',j.GetLowerLimitAttr().Get(),j.GetUpperLimitAttr().Get())
fill=stage.GetPrimAtPath(base+'/Base/Fill'); assert fill
for f,l,m in [(0,0,60),(1350,450,546),(2700,900,1032),(2760,900,1032)]:
    actual=fill.GetAttribute('fill:volumeLiters').Get(f); mass=UsdPhysics.MassAPI.Get(stage,base+'/Base').GetMassAttr().Get(f)+.27
    assert abs(actual-l)<.01 and abs(mass-m)<.01,(f,actual,mass)
    print(f/30, 's:', actual,'L',mass,'kg')
print('Static composition and joint-anchor checks passed; actual contact/friction still needs Play test.')
