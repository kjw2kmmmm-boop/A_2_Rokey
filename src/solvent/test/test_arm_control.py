"""마스터 로봇 팔 자세(누출 확인 자세, 접기) 계산 테스트 (ROS 없이)."""
import math
from pathlib import Path

import numpy as np
import pytest
from solvent.arm.leak_inspect_plan import (
    camera_matrix, InspectOptions, look_target, plan_direct, plan_look, view_coverage,
)
from solvent.arm.m0609_kinematics import ArmModel, make_pose
from solvent.arm.valve_close_plan import PlanOptions
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def _params(name, node):
    return yaml.safe_load((CONFIG / name).read_text())[node]['ros__parameters']


def _setup():
    amr = _params('amr_control.yaml', 'amr_control_node')
    arm = _params('arm_control.yaml', 'arm_control_node')
    view = _params('leak_inspect.yaml', 'leak_inspect')
    plan = PlanOptions(body_half_m=tuple(amr['body_half_m']), deck_top_m=amr['deck_top_m'],
                       body_margin_m=amr['body_margin_m'])
    keys = ('view_backs_m', 'view_heights_m', 'view_rolls_deg', 'image_size_px', 'hfov_deg',
            'usable_rows_frac', 'edge_margin_px', 'coverage_margin_m', 'min_coverage',
            'min_camera_distance_m')
    options = InspectOptions(plan=plan, **{k: view[k] for k in keys})
    model = ArmModel(make_pose(amr['arm_mount_xyz_m']))
    model.tcp = make_pose(arm['wrist_camera_xyz_m'], arm['wrist_camera_wxyz'])
    seeds = np.array(amr['ik_seeds_rad']).reshape(-1, 6)
    return model, options, np.array(amr['home_joints_rad']), seeds


def test_look_target_covers_all_boxes():
    center, radius = look_target([(1.0, 2.0, 1.3, 2.4)])
    assert center == pytest.approx((1.15, 2.2)) and radius == pytest.approx(0.25)
    center, radius = look_target([(0.0, 0.0, 0.2, 0.2), (0.4, 0.0, 0.6, 0.2)])
    assert center == pytest.approx((0.3, 0.1))
    assert radius == pytest.approx(math.hypot(0.3, 0.1))


@pytest.mark.parametrize('boxes', [[], [(1.0, 0.0, 1.0, 1.0)], [(0.0, float('nan'), 1.0, 1.0)]])
def test_look_target_rejects_bad_boxes(boxes):
    with pytest.raises(ValueError):
        look_target(boxes)


@pytest.mark.parametrize('gap_m', [0.5, 0.8])
def test_look_then_home_from_both_stop_distances(gap_m):
    """시험한 거리(0.5 m)와 권장 거리(0.8 m: 로봇 앞면 ↔ 누출 중심) 모두 보고 접을 수 있다."""
    model, options, home, seeds = _setup()
    base = make_pose((0.0, 0.0, 0.10))
    leak = (0.466 + gap_m, 0.0)
    center, radius = look_target([(leak[0] - 0.2, -0.2, leak[0] + 0.2, 0.2)])
    plan = plan_look(model, base, center, home, seeds, options, 0.0, radius)
    camera = base @ model.fk(plan.q)
    seen = view_coverage(camera, camera_matrix(options), options.image_size_px, center, radius,
                         0.0, options.usable_rows_frac, options.edge_margin_px)
    assert seen >= options.min_coverage
    path = plan_direct(model, base, plan.q, home, options.plan)
    assert np.allclose(path[-1], home)


def test_plan_direct_refuses_path_into_body():
    model, options, home, _ = _setup()
    with pytest.raises(ValueError):
        plan_direct(model, make_pose((0.0, 0.0, 0.10)), home,
                    [math.pi, math.radians(120), 0.5, 0.0, 0.0, 0.0], options.plan)


def test_far_leak_fails_without_solving_ik_and_checkpoint_stops():
    """닿지 않는 누출은 IK 를 풀지 않고 바로 실패하고, 계산 중 취소할 수 있다."""
    model, options, home, seeds = _setup()
    base = make_pose((0.0, 0.0, 0.10))
    calls = []
    with pytest.raises(ValueError):
        plan_look(model, base, (4.0, 0.0), home, seeds, options, 0.0, 0.2,
                  lambda: calls.append(1))
    assert not calls

    def cancel():
        raise RuntimeError('취소')
    with pytest.raises(RuntimeError):
        plan_look(model, base, (1.27, 0.0), home, seeds, options, 0.0, 0.2, cancel)


def _rework_look(min_height_m: float, rework: bool):
    """arm_control_node._look_options_for 를 ROS 없이 부른다."""
    from types import SimpleNamespace
    from solvent.arm.arm_control_node import ArmControlNode
    _model, options, _home, _seeds = _setup()
    node = SimpleNamespace(look_options=options, rework_look_min_height_m=min_height_m)
    return options, ArmControlNode._look_options_for(node, rework)


def test_rework_look_keeps_only_high_cameras():
    """2회차 이상만 카메라 높이 후보를 rework_look_min_height_m 이상으로 줄인다."""
    options, first = _rework_look(1.0, rework=False)
    assert first is options
    _, rework = _rework_look(1.0, rework=True)
    assert rework.view_heights_m and min(rework.view_heights_m) >= 1.0
    options, off = _rework_look(0.0, rework=True)
    assert off is options
    options, too_high = _rework_look(9.0, rework=True)  # 남는 후보가 없으면 원래 후보
    assert too_high is options


def test_small_leftover_is_seen_from_a_high_camera():
    """
    2회차의 작은 얼룩(약 15 x 12 cm, 로봇 앞 1.0~1.15 m)도 1.2 m 이상 높이에서 다 보이는 자세가 있다.

    2026-12-21 Isaac: 낮은 0.6 m 자세는 예상 100% 였지만 실제 55~68% 만 관측됐다.
    """
    model, options, home, seeds = _setup()
    base = make_pose((0.0, 0.0, 0.10))
    _, high = _rework_look(1.2, rework=True)
    center, radius = look_target([(1.0, -0.05, 1.15, 0.07)])
    low_plan = plan_look(model, base, center, home, seeds, options, 0.0, radius)
    high_plan = plan_look(model, base, center, home, seeds, high, 0.0, radius)
    assert low_plan.height_m < 1.2 <= high_plan.height_m
    assert high_plan.coverage >= options.min_coverage
