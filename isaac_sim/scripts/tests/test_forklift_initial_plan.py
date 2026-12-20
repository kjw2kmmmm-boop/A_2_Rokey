"""지게차 초기 지정 좌표(lift_initial) 계획·검증 (Isaac 없이)."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import forklift_initial_plan as p  # noqa: E402, I100


def test_pose_defaults_match_demo_sequence_yaml():
    pose = p.pose_from_config({})
    assert (pose.x_m, pose.y_m, pose.yaw_rad) == (2.0, 3.5, 0.0)


def test_pose_from_config_overrides_and_validates():
    pose = p.pose_from_config({'lift_initial_x_m': 1.0, 'lift_initial_yaw_rad': 0.0})
    assert (pose.x_m, pose.y_m, pose.yaw_rad) == (1.0, 3.5, 0.0)
    with pytest.raises(ValueError):
        p.pose_from_config({'lift_initial_x_m': float('nan')})
    with pytest.raises(ValueError):
        p.pose_from_config({'lift_initial_y_m': '북쪽'})


def test_load_initial_pose_yaml_and_missing_file(tmp_path):
    path = tmp_path / 'forklift_initial.yaml'
    path.write_text('lift_initial_x_m: 2.0\nlift_initial_y_m: 3.5\nlift_initial_yaw_rad: 1.5708\n',
                    encoding='utf-8')
    pose = p.load_initial_pose(path)
    assert (pose.x_m, pose.yaw_rad) == (2.0, 1.5708)
    assert p.load_initial_pose(tmp_path / '없음.yaml') == p.InitialPose()


def test_validate_accepts_empty_forks_at_config_pose():
    p.validate_initial_drive(pose=p.InitialPose(), x_m=2.0, y_m=3.5)


@pytest.mark.parametrize('kwargs', [
    {'carrying_tank': 'N_2'},          # 이송 중 짐
    {'loaded_tank': 'N_2'},            # 실제로 포크에 짐
    {'active_tank': 'N_2'},            # 이송 진행 중
])
def test_validate_rejects_carrying_and_active(kwargs):
    with pytest.raises(ValueError, match='lift_initial'):
        p.validate_initial_drive(pose=p.InitialPose(), x_m=2.0, y_m=3.5, **kwargs)


def test_validate_rejects_moved_or_unknown_goal():
    with pytest.raises(ValueError, match='설정 초기 좌표'):
        p.validate_initial_drive(pose=p.InitialPose(), x_m=2.1, y_m=3.5)
    with pytest.raises(ValueError):
        p.validate_initial_drive(pose=p.InitialPose(), x_m=float('nan'), y_m=3.5)


def test_plan_on_aisle_has_no_retreat():
    steps = p.plan_initial_drive((10.4, 1.0 + 2.5), (0.0, -1.0), p.InitialPose())
    # y=3.5 통로 위라 후진 없음, _go_to_initial 한 단계만
    assert [s[0] for s in steps] == ['go_to_initial']
    # 몸통 2.0 m 에 서려면 동쪽을 볼 때 축은 2.0 + 0.65 m
    assert steps[0][1] == pytest.approx((2.65, 3.5))
    assert steps[0][2] == pytest.approx(0.0, abs=0.01)


def test_plan_retreats_from_slot_lane_to_aisle():
    # B 앞 차로(y=1.0)에서 북쪽을 보고 있다: 통로 중심선까지 후진 목표 (10.4, 3.5)
    steps = p.plan_initial_drive((10.4, 1.0), (0.0, 1.0), p.InitialPose())
    assert steps[0][0] == 'retreat'
    assert steps[0][1] == pytest.approx((10.4, 3.5))
    assert steps[1][0] == 'go_to_initial'


def test_plan_retreat_along_diagonal_heading():
    # 북동쪽 45°로 기울어진 채 차로에 있으면 중심선에 닿는 후진 목표를 구한다
    steps = p.plan_initial_drive((10.0, 5.5), (0.7071, 0.7071), p.InitialPose())
    kind, target = steps[0]
    assert kind == 'retreat'
    assert target[1] == pytest.approx(3.5)
    assert target[0] == pytest.approx(10.0 - (5.5 - 3.5), abs=0.01)


def test_plan_rejects_retreat_without_forward_y():
    with pytest.raises(ValueError):
        p.plan_initial_drive((10.0, 6.0), (1.0, 0.0), p.InitialPose())

