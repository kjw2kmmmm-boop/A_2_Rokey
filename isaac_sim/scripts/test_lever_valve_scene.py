"""레버 밸브의 상대 회전과 창고 검토 씬의 런타임 배치를 검증한다."""

from math import cos, radians, sin
from pathlib import Path

from isaac_sim.scripts.lever_valve_scene import _is_open_angle, _lever_angle_deg, LeverValves
import pytest


def _rotation(deg: float) -> tuple[float, float, float, float]:
    half = radians(deg) / 2.0
    return 0.0, 0.0, sin(half), cos(half)


@pytest.mark.parametrize('base_deg, relative_deg', [(0, 0), (0, 45), (180, 90), (0, -90)])
def test_lever_angle_uses_fixed_body_frame(base_deg: float, relative_deg: float) -> None:
    """반대 방향으로 배치된 A/B 모두 밸브 자체의 회전각을 읽는다."""
    assert _lever_angle_deg(_rotation(base_deg), _rotation(base_deg + relative_deg)) \
        == pytest.approx(relative_deg)


def test_side_mount_retains_closed_and_open_joint_angles() -> None:
    """장착 시 적용한 오프셋을 제외하고 조인트의 실제 열림을 판단한다."""
    assert _is_open_angle(90.0) is False
    assert _is_open_angle(135.0) is False
    assert _is_open_angle(-180.0) is True
    assert _is_open_angle(None) is None


def test_runtime_valves_preserve_existing_pipe() -> None:
    """A/B 모두 통로 쪽에 설치하고 닫힌 손잡이는 아래로 향하게 한다."""
    pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom, UsdPhysics

    scene = Path(__file__).resolve().parents[1] / 'scenes/solvent_swing_fill_review.usda'
    stage = Usd.Stage.Open(str(scene))
    root_before = stage.GetRootLayer().ExportToString()
    valves = LeverValves(stage)
    cache = UsdGeom.XformCache()
    for station_id, path in valves.paths.items():
        parent = path.rsplit('/', 1)[0]
        joint = UsdPhysics.RevoluteJoint.Get(stage, f'{path}/Rotate')
        assert joint.GetUpperLimitAttr().Get() == 90.0
        assert str(joint.GetBody1Rel().GetTargets()[0]) == f'{path}/Handle'
        pipe = stage.GetPrimAtPath(f'{parent}/FixedRun')
        assert pipe.IsActive()
        assert stage.GetPrimAtPath(f'{parent}/Reducer').IsActive()
        assert not stage.GetSessionLayer().GetPrimAtPath(pipe.GetPath())
        assert stage.GetSessionLayer().GetPrimAtPath(path)
        mount = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path)).ExtractTranslation()
        pipe_center = cache.GetLocalToWorldTransform(pipe).ExtractTranslation()
        # 밸브는 고정 배관 중심선 위에 끼워진다.
        assert mount[1] == pytest.approx(pipe_center[1])
        assert mount[2] == pytest.approx(pipe_center[2])
        handle = stage.GetPrimAtPath(f'{path}/Handle')
        grip = stage.GetPrimAtPath(f'{path}/Handle/GraspPoints/GripCenter')
        # A(북)는 -Y, B(남)는 +Y 통로 쪽으로 손잡이가 나와 서로 마주 본다.
        direction = -1.0 if station_id == 'A' else 1.0
        grip_y = cache.GetLocalToWorldTransform(grip).ExtractTranslation()[1]
        assert (grip_y - pipe_center[1]) * direction > 0.0
        grip_z = cache.GetLocalToWorldTransform(grip).ExtractTranslation()[2]
        handle_z = cache.GetLocalToWorldTransform(handle).ExtractTranslation()[2]
        assert grip_z < handle_z
    assert stage.GetRootLayer().ExportToString() == root_before
