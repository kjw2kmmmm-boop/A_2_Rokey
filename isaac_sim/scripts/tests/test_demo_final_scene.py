"""
시연 최종 조립 씬(demo_final.usda) 시험.

- 다른 씬이면 forklift_full_cycle 이 시작을 거부하는지 (_require_demo_scene)
- 지게차 시작 자세가 세 파일에서 같은지:
  demo_final.usda (rotateZ), isaac_sim/config/forklift_initial.yaml,
  src/solvent/config/demo_sequence.yaml
  지게차 전방은 몸통 로컬 -X 라 map 방향(yaw) = rotateZ - 180°.
pxr 없이 usda 텍스트를 읽는다.
"""
import math
from pathlib import Path
import re
from types import SimpleNamespace

import pytest
import yaml

import forklift_full_cycle as full

REPO = Path(__file__).resolve().parents[3]
SCENE = REPO / full.DEMO_SCENE
POSITION_TOLERANCE_M = 1e-6
YAW_TOLERANCE_RAD = 1e-6


def _stage(path):
    return SimpleNamespace(GetRootLayer=lambda: SimpleNamespace(realPath=str(path)))


def test_demo_scene_is_accepted():
    full._require_demo_scene(_stage(SCENE), REPO)


@pytest.mark.parametrize('scene', ['ridgeback_m0609_navigation.usda',
                                   'forklift_navigation_review.usda'])
def test_other_scene_is_refused(scene):
    with pytest.raises(RuntimeError, match='시연 씬이 아님'):
        full._require_demo_scene(_stage(REPO / 'isaac_sim/scenes' / scene), REPO)


def test_unsaved_stage_is_refused():
    with pytest.raises(RuntimeError, match='시연 씬이 아님'):
        full._require_demo_scene(_stage(''), REPO)


def _scene_forklift_pose():
    text = SCENE.read_text(encoding='utf-8')
    block = text[text.index('def Xform "Forklift"'):]
    x, y, _ = (float(v) for v in re.search(
        r'xformOp:translate\s*=\s*\(([^)]*)\)', block).group(1).split(','))
    rotate_deg = float(re.search(r'xformOp:rotateZ\s*=\s*([-\d.]+)', block).group(1))
    return x, y, math.radians(rotate_deg - 180.0)


def _wrap(angle_rad):
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def test_forklift_start_pose_matches_in_three_files():
    scene_x, scene_y, scene_yaw = _scene_forklift_pose()
    isaac = yaml.safe_load((REPO / 'isaac_sim/config/forklift_initial.yaml').read_text())
    demo = yaml.safe_load((REPO / 'src/solvent/config/demo_sequence.yaml').read_text())
    demo = demo['demo_sequence']['ros__parameters']
    poses = {
        'demo_final.usda': (scene_x, scene_y, scene_yaw),
        'forklift_initial.yaml': (isaac['lift_initial_x_m'], isaac['lift_initial_y_m'],
                                  isaac['lift_initial_yaw_rad']),
        'demo_sequence.yaml': (*demo['lift_initial_xy_m'], demo['lift_initial_yaw_rad']),
    }
    ref_x, ref_y, ref_yaw = poses['forklift_initial.yaml']
    for name, (x, y, yaw) in poses.items():
        assert abs(x - ref_x) < POSITION_TOLERANCE_M, name
        assert abs(y - ref_y) < POSITION_TOLERANCE_M, name
        assert abs(_wrap(yaw - ref_yaw)) < YAW_TOLERANCE_RAD, name
