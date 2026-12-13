"""USD 세션 레이어에서 A/B 커플러 생성과 연결 관측을 검증한다."""

from isaac_sim.scripts.runtime_couplers import RuntimeCouplers
from isaac_sim.scripts.scene_pipe_observation import PipeObservation, ScenePipeReader
import pytest


def test_runtime_couplers_use_session_layer_and_distinct_tanks() -> None:
    """안착 후에만 연결하고 원본 레이어와 기존 배치를 보존한다."""
    pytest.importorskip('pxr')
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    pipes, tanks = {}, {}
    for index, key in enumerate(('A', 'B')):
        station = UsdGeom.Xform.Define(stage, f'/World/IBC/Filling/{key}').GetPrim()
        station.CreateAttribute('station:id', Sdf.ValueTypeNames.String).Set(key)
        pipes[key] = f'{station.GetPath()}/Coupler'
        tanks[key] = f'/World/IBC/Storage/Tank{key}'
        pipe = UsdGeom.Xform.Define(stage, pipes[key])
        tank = UsdGeom.Xform.Define(stage, tanks[key])
        pipe_translation = pipe.AddTranslateOp()
        pipe_translation.Set(Gf.Vec3d(index, 0, 3))
        pipe_translation.Set(Gf.Vec3d(index, 0, 1), 168)
        tank.AddTranslateOp().Set(Gf.Vec3d(index, 0, 0))
        for body in (pipe, tank):
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdGeom.Xform.Define(stage, pipes[key] + '/MatingPoint')

    root_before = stage.GetRootLayer().ExportToString()
    couplers = RuntimeCouplers(stage, pipes)
    with pytest.raises(ValueError, match='안착'):
        couplers.connect('A', tanks['A'], pipes['A'] + '/MatingPoint', seat_confirmed=False)
    couplers.connect('A', tanks['A'], pipes['A'] + '/MatingPoint',
                     seat_confirmed=True, time_code=168)
    with pytest.raises(ValueError, match='이미'):
        couplers.connect('B', tanks['A'], pipes['B'] + '/MatingPoint', seat_confirmed=True)
    couplers.connect('B', tanks['B'], pipes['B'] + '/MatingPoint',
                     seat_confirmed=True, time_code=168)

    reader = ScenePipeReader(stage, couplers.bindings, couplers.tank_paths)
    for key, binding in couplers.bindings.items():
        assert reader(key) == PipeObservation(True, tanks[key])
        joint = UsdPhysics.FixedJoint.Get(stage, binding.joint_path)
        assert joint.GetLocalPos0Attr().Get() == Gf.Vec3f(0, 0, 0)
        assert joint.GetLocalPos1Attr().Get() == Gf.Vec3f(0, 0, 1)
        assert stage.GetSessionLayer().GetPrimAtPath(binding.joint_path)
    assert stage.GetRootLayer().ExportToString() == root_before
