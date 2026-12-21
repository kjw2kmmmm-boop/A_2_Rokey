"""밸브 열기·잠그기: 빨간 손잡이 인식과 경로 계산 시험 (ROS 없이)."""
from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest
from solvent.arm.m0609_closed_ik import all_arm_poses
from solvent.arm.m0609_kinematics import ArmModel, axis_angle_matrix, make_pose
from solvent.arm.valve_close_plan import PlanOptions
from solvent.arm.valve_operate_plan import (
    align_to_measurement, gap_function, lever_center_at, load_operate_specs, load_tank_places, OperateOptions,
    obstacles, plan_operate, plan_views, spec_at_place, tank_id_of,
)
from solvent.vision.valve_handle_detector import find_handle
from valve_scene import INTRINSICS, render
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
PARAMS = yaml.safe_load((CONFIG / 'amr_control.yaml').read_text(encoding='utf-8'))
PARAMS = PARAMS['amr_control_node']['ros__parameters']
DATA = yaml.safe_load((CONFIG / 'valves.yaml').read_text(encoding='utf-8'))
VALVES = load_operate_specs(DATA)
PLACES = load_tank_places(DATA, VALVES)
HOME = PARAMS['home_joints_rad']
ARM = ArmModel(make_pose(PARAMS['arm_mount_xyz_m']), tcp_offset_m=PARAMS['tcp_offset_m'])
CAMERA = ArmModel(make_pose(PARAMS['arm_mount_xyz_m']))
CAMERA.tcp = make_pose([-0.0115, 0.045, 0.0526], [0.0, 0.0, 0.0, 1.0])
OPTIONS = OperateOptions(PlanOptions())
LOW, TOP = 'IBC_North_2_Outlet', 'IBC_South_3_Top'
TOP_AT_A, LOW_AT_B = 'S_3 위 밸브, A', 'N_2 아래 밸브, B'          # 보관 칸과 방향이 반대인 작업장
VALVES[TOP_AT_A] = spec_at_place(VALVES[TOP], 'A', PLACES)
VALVES[LOW_AT_B] = spec_at_place(VALVES[LOW], 'B', PLACES)


def _base(spec, x_m=0.0, y_m=0.0, yaw_deg=0.0) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = axis_angle_matrix((0, 0, 1), spec.stop[2] + math.radians(yaw_deg))
    pose[:3, 3] = (spec.stop[0] + x_m, spec.stop[1] + y_m, 0.026)
    return pose


def _moved(spec, shift) -> object:
    shift = np.array(shift, float)
    return replace(spec, pivot_m=spec.pivot_m + shift, lever_center_m=spec.lever_center_m + shift,
                   grip_m=spec.grip_m + shift, boxes_m=spec.boxes_m + shift)


def test_every_tank_has_both_valves():
    valves = load_operate_specs(DATA)
    assert len(valves) == 16
    for name, spec in valves.items():
        assert spec.stop is not None
        opened = lever_center_at(spec, spec.open_angle_rad) - lever_center_at(spec, 0.0)
        if name.endswith('_Top'):
            assert opened[2] > 0.03                                  # 위로 올리면 열림
        else:
            to_robot = np.array(spec.stop[:2]) - spec.pivot_m[:2]
            assert opened[:2] @ to_robot / np.linalg.norm(to_robot) > 0.02    # 로봇 쪽으로 돌리면 열림
            assert abs(opened[2]) < 1e-6


def test_valve_values_follow_the_tank():
    assert tank_id_of(TOP) == 'S_3'
    top = VALVES[TOP_AT_A]
    assert np.allclose(top.pivot_m, (10.4, 5.965, 1.224)) and np.allclose(top.axis, (0, -1, 0), atol=1e-9)
    assert 0.0 < 6.0 - top.stop[1] < 1.5 and math.isclose(top.stop[2], math.pi / 2)
    assert len(top.boxes_m) == len(VALVES[TOP].boxes_m) + 5                 # 주입 배관이 더해진다
    home = spec_at_place(VALVES[TOP], 'S_3', PLACES)
    assert np.allclose(home.grip_m, VALVES[TOP].grip_m) and np.allclose(home.boxes_m, VALVES[TOP].boxes_m)
    slots = yaml.safe_load((CONFIG / 'facility_slots.yaml').read_text(encoding='utf-8'))
    for slot in next(value for value in slots.values() if isinstance(value, list)):
        want = (slot['x_m'], slot['y_m'], math.radians(slot['yaw_deg']))
        assert np.allclose(PLACES.places[slot['name']], want)
    with pytest.raises(ValueError, match='carrier'):
        spec_at_place(VALVES[TOP], 'carrier', PLACES)


def test_closed_ik_gives_every_arm_pose():
    rng = np.random.default_rng(1)
    for _ in range(50):
        q = rng.uniform(-2.4, 2.4, 6)
        target = ARM.fk(q)
        poses = all_arm_poses(ARM, target)
        assert min(np.abs((p - q + math.pi) % (2 * math.pi) - math.pi).max() for p in poses) < 0.02
        assert all(np.allclose(ARM.fk(p), target, atol=5e-3) for p in poses)
    far = np.eye(4)
    far[0, 3] = 3.0
    assert all_arm_poses(ARM, far) == []


def test_bad_valve_file_is_refused():
    with pytest.raises(ValueError):
        load_operate_specs({'valves': DATA['valves']})


@pytest.mark.parametrize('valve_id', [LOW, TOP, TOP_AT_A, LOW_AT_B])
@pytest.mark.parametrize('angle_deg', [0.0, 40.0, 90.0])
def test_red_handle_gives_center_and_angle(valve_id, angle_deg):
    spec = VALVES[valve_id]
    real = _moved(spec, (0.05, -0.03, 0.02))
    q = next(plan_views(CAMERA, spec, _base(spec, 0.05, 0.04, 4.0), HOME, OPTIONS))[-1]
    view = _base(spec, 0.05, 0.04, 4.0) @ CAMERA.fk(q)
    rgb, depth_m = render(real, math.radians(angle_deg), view)
    seen = find_handle(rgb, depth_m, INTRINSICS, view, lever_center_at(spec, math.radians(45)), spec.axis,
                       spec.lever_size_m)
    assert np.linalg.norm(seen.center_m - lever_center_at(real, math.radians(angle_deg))) < 0.012
    found, angle = align_to_measurement(spec, seen.center_m, seen.direction, OPTIONS)
    assert abs(math.degrees(angle) - angle_deg) < 8.0
    assert np.linalg.norm(found.pivot_m - real.pivot_m) < 0.015


def test_no_handle_or_wrong_red_thing_is_refused():
    spec = VALVES[LOW]
    view = np.eye(4)
    view[:3, :3] = np.column_stack([(1, 0, 0), (0, 0, -1), (0, 1, 0)])
    view[:3, 3] = lever_center_at(spec, 0.0) - (0.0, 0.4, 0.0)
    rgb, depth_m = render(spec, 0.0, view)
    middle = lever_center_at(spec, 0.0)
    with pytest.raises(ValueError, match='보이지 않'):
        find_handle(np.zeros_like(rgb), depth_m, INTRINSICS, view, middle, spec.axis, spec.lever_size_m)
    with pytest.raises(ValueError, match='근처에 없'):
        find_handle(rgb, depth_m, INTRINSICS, view, middle + (0.5, 0.0, 0.0), spec.axis, spec.lever_size_m)
    with pytest.raises(ValueError, match='길이'):
        find_handle(rgb, depth_m, INTRINSICS, view, middle, spec.axis, (0.25, 0.018, 0.013))


@pytest.mark.parametrize('valve_id, error', [
    (LOW, (0.0, 0.0, 0.0)), (LOW, (0.12, 0.06, 6.0)), (LOW, (-0.12, -0.06, -6.0)),
    (TOP, (0.0, 0.0, 0.0)), (TOP, (0.08, 0.08, 6.0)), (TOP, (-0.08, -0.08, -6.0)),
    (TOP_AT_A, (0.0, 0.0, 0.0)), (TOP_AT_A, (0.08, 0.08, 6.0)), (TOP_AT_A, (-0.08, -0.08, -6.0)),
    (LOW_AT_B, (0.0, 0.0, 0.0))])
@pytest.mark.parametrize('opening', [True, False])
def test_turns_the_handle_even_when_parked_off_the_stop(valve_id, error, opening):
    spec = VALVES[valve_id]
    base = _base(spec, *error)
    start, goal = (0.0, spec.open_angle_rad) if opening else (spec.open_angle_rad, 0.0)
    plan = plan_operate(ARM, spec, base, HOME, HOME, start, goal, OPTIONS)
    assert [stage[2] for stage in plan.stages] == ['close', 'open', None, None]   # 놓고 빼기, 접기 (따로 바꿀 수 있게)
    approach, turn, away, fold = (stage[1] for stage in plan.stages)
    back = [*away, *fold[1:]]
    assert np.allclose(away[-1], fold[0])
    assert np.allclose(approach[0], HOME) and np.allclose(back[-1], HOME)
    assert np.allclose(approach[-1], turn[0]) and np.allclose(turn[-1], back[0])
    for q, angle in ((turn[0], start), (turn[-1], goal)):
        tcp = base @ ARM.fk(q)
        grip = tcp[:3, 3] + tcp[:3, 2] * spec.grip_back_off_m
        want = spec.pivot_m + axis_angle_matrix(spec.axis, angle) @ (spec.grip_m - spec.pivot_m)
        assert np.linalg.norm(grip - want) < 4e-3
    gap = gap_function(ARM, base, obstacles(spec))
    for path, closed in ((approach, False), (turn, True), (back, False)):
        for a, b in zip(path[:-1], path[1:]):
            assert min(gap(a + (b - a) * k / 20, closed) for k in range(21)) > 0.0     # 탱크에 닿지 않는다


def test_refuses_when_too_far():
    spec = VALVES[LOW]
    with pytest.raises(ValueError, match='닿지 않'):
        plan_operate(ARM, spec, _base(spec, 0.0, -0.8), HOME, HOME, 0.0, spec.open_angle_rad, OPTIONS)


def test_measurement_far_from_expected_is_refused():
    spec = VALVES[LOW]
    with pytest.raises(ValueError, match='떨어져'):
        align_to_measurement(spec, lever_center_at(spec, 0.0) + (0.0, 0.3, 0.0), np.array([1.0, 0, 0]), OPTIONS)


@pytest.mark.parametrize('angle_deg', [0.0, 45.0, 90.0])
def test_handle_is_measured_when_half_of_it_is_not_red(angle_deg):
    """Isaac 의 색 영상에는 아래 손잡이의 축 쪽 절반이 배경색으로 나온다. 깊이로 이어서 전체를 잰다."""
    spec = VALVES[LOW]
    base = _base(spec)
    camera = base @ CAMERA.fk(next(plan_views(CAMERA, spec, base, HOME, OPTIONS))[-1])
    rgb, depth = render(spec, math.radians(angle_deg), camera)
    rows, cols = np.nonzero(depth > 0)
    rays = np.column_stack([(cols - INTRINSICS[0, 2]) / INTRINSICS[0, 0], (rows - INTRINSICS[1, 2]) / INTRINSICS[1, 1],
                            np.ones(len(rows))])
    points = (rays * depth[rows, cols, None]) @ camera[:3, :3].T + camera[:3, 3]
    hidden = np.linalg.norm((points - spec.pivot_m)[:, :2], axis=1) < 0.035
    rgb[rows[hidden], cols[hidden]] = 70
    middle = (lever_center_at(spec, 0.0) + lever_center_at(spec, spec.open_angle_rad)) / 2
    seen = find_handle(rgb, depth, INTRINSICS, camera, middle, spec.axis, spec.lever_size_m)
    moved, angle = align_to_measurement(spec, seen.center_m, seen.direction, OPTIONS)
    assert np.linalg.norm(moved.pivot_m - spec.pivot_m) < 0.012
    assert abs(math.degrees(angle) - angle_deg) < 8.0


def test_side_stop_keeps_the_body_off_the_front_spill():
    """오른쪽 옆에서 잠근다: 차체가 밸브 앞 1.2 m 누출(앞뒤 1 m, 좌우 0.46 m)과 5 cm 떨어지고, 팔이 손잡이를 돌린다."""
    from solvent.arm.valve_operate_plan import side_spec
    for valve_id, want in ((LOW, (5.55, 4.80, math.pi)), ('IBC_South_3_Outlet', (5.75, 2.20, 0.0))):
        spec = side_spec(VALVES[valve_id])
        assert np.allclose(spec.stop[:2], want[:2]) and math.isclose(math.cos(spec.stop[2]), math.cos(want[2]))
    spec = side_spec(VALVES[LOW])
    x, y, yaw = spec.stop
    body_x = x + np.array([-1, 1]) * PARAMS['body_half_m'][0]
    spill_x = spec.pivot_m[0] + np.array([-1, 1]) * 0.23
    assert body_x.min() - spill_x.max() >= 0.05
    base = _base(spec)
    for start, goal in ((spec.open_angle_rad, 0.0), (0.0, spec.open_angle_rad)):
        plan_operate(ARM, spec, base, HOME, HOME, start, goal, OPTIONS)
    assert next(plan_views(CAMERA, spec, base, HOME, OPTIONS), None) is not None
    with pytest.raises(ValueError, match='옆'):
        side_spec(VALVES[TOP])


@pytest.mark.parametrize('valve_id', [name for name in VALVES if name.endswith('_Outlet')])
def test_every_low_valve_closes_from_the_side_without_hitting_any_tank(valve_id):
    """8개 아래 밸브 모두: 오른쪽 옆 정지점에서 열고 잠그며, 팔이 그 탱크와 옆 탱크에 닿지 않는다."""
    from solvent.arm.valve_operate_plan import side_spec
    spec = side_spec(VALVES[valve_id])
    assert len(spec.neighbor_boxes_m) > 0          # 옆 탱크를 알고 있다
    base = _base(spec)
    gap = gap_function(ARM, base, obstacles(spec))
    for start, goal in ((spec.open_angle_rad, 0.0), (0.0, spec.open_angle_rad)):
        plan = plan_operate(ARM, spec, base, HOME, HOME, start, goal, OPTIONS)
        for index, (_, path, _) in enumerate(plan.stages):      # 둘째 단계(돌리기)만 손을 쥔 채
            for a, b in zip(path[:-1], path[1:]):
                assert min(gap(a + (b - a) * k / 10, index == 1) for k in range(11)) > 0.0


@pytest.mark.parametrize('valve_id', [v for v in VALVES if v.endswith('_Outlet')])
def test_side_close_backs_the_base_off_before_folding(valve_id):
    """잠그고 놓은 자세 그대로 차체를 탱크 정면 반대쪽으로 20 cm 뺀 뒤 접는다. 빼는 동안과 접는 길 모두 안 닿는다."""
    from solvent.arm.valve_operate_plan import plan_shift_then_home, side_spec
    spec = side_spec(VALVES[valve_id])
    base = _base(spec)
    plan = plan_operate(ARM, spec, base, HOME, HOME, spec.open_angle_rad, 0.0, OPTIONS)
    released = plan.stages[2][1][-1]
    moved, fold = plan_shift_then_home(ARM, spec, base, released, HOME, 0.20, OPTIONS)
    shift = moved[:3, 3] - base[:3, 3]
    assert np.linalg.norm(shift) == pytest.approx(0.20)
    toward_tank = np.array([math.cos(spec.front_yaw_rad), math.sin(spec.front_yaw_rad), 0.0])
    assert shift @ toward_tank == pytest.approx(-0.20)              # 탱크에서 똑바로 멀어진다 (옆 누출 쪽 아님)
    assert np.allclose(fold[0], released) and np.allclose(fold[-1], HOME)
    gap = gap_function(ARM, moved, obstacles(spec))
    for a, b in zip(fold[:-1], fold[1:]):
        assert min(gap(a + (b - a) * k / 10, False) for k in range(11)) > 0.0


DECK = OperateOptions(PlanOptions(deck_obstacles_m=tuple(
    tuple(PARAMS['deck_obstacles_m'][i:i + 5]) for i in range(0, len(PARAMS['deck_obstacles_m']), 5))))
STUCK_Q = np.radians([74.3, -90.9, 115.0, 0.0, 75.1, 0.0])   # 2026-12-18 Isaac: 흡입기 손잡이에 걸린 자세


def test_deck_tool_handles_are_obstacles():
    """실제로 걸린 자리: 그 자세에서 홈으로 곧장 접으면 위팔(0.85 m)이 흡입기 손잡이(0.92 m) 위를 쓴다."""
    from solvent.arm.valve_close_plan import arm_collides
    assert len(DECK.plan.deck_obstacles_m) == 2
    sweep = [STUCK_Q + (np.array(HOME) - STUCK_Q) * k / 20 for k in range(21)]
    assert any(arm_collides(ARM, q, -1.0, DECK.plan) for q in sweep)
    assert not any(arm_collides(ARM, q, -1.0, PlanOptions()) for q in sweep)   # 예전 모델은 못 봤다
    assert not arm_collides(ARM, HOME, -1.0, DECK.plan)        # 접은 자세는 두 손잡이 사이


def _path_hits_deck(path) -> bool:
    from solvent.arm.valve_close_plan import arm_collides
    return any(arm_collides(ARM, a + (b - a) * k / 10, -1.0, DECK.plan)
               for a, b in zip(path[:-1], path[1:]) for k in range(11))


@pytest.mark.parametrize('valve_id', sorted(VALVES))
def test_every_valve_plan_avoids_deck_tool_handles(valve_id):
    """손잡이를 장애물로 넣어도 모든 밸브를 열고 잠그는 길이 있고, 접는 길도 손잡이를 피한다."""
    from solvent.arm.valve_operate_plan import plan_shift_then_home, side_spec
    low = valve_id.endswith('_Outlet')
    spec = side_spec(VALVES[valve_id]) if low else VALVES[valve_id]
    base = _base(spec)
    for start, goal in ((spec.open_angle_rad, 0.0), (0.0, spec.open_angle_rad)):
        plan = plan_operate(ARM, spec, base, HOME, HOME, start, goal, DECK)
        for _, path, _ in plan.stages:
            assert not _path_hits_deck(path)
    if low:
        released = plan_operate(ARM, spec, base, HOME, HOME, spec.open_angle_rad, 0.0, DECK).stages[2][1][-1]
        _, fold = plan_shift_then_home(ARM, spec, base, released, HOME, 0.20, DECK)
        assert not _path_hits_deck(fold)


def test_align_at_angle_keeps_the_measured_center():
    """카메라 각도가 틀려도 토픽 각도로 맞추면 회전축이 실제 자리로 온다 (2026-12-21: 카메라 67°, 실제 89°)."""
    from solvent.arm.valve_operate_plan import align_at_angle
    spec = VALVES[LOW]
    real = _moved(spec, (-0.10, 0.04, 0.0))
    true_rad, wrong_rad = math.radians(89.0), math.radians(67.0)
    center = lever_center_at(real, true_rad)
    wrong = align_at_angle(spec, center, wrong_rad, OPTIONS)
    right = align_at_angle(spec, center, true_rad, OPTIONS)
    assert np.linalg.norm(right.pivot_m - real.pivot_m) < 1e-9
    # 틀린 각도면 회전축이 1 cm 넘게 어긋난다
    assert np.linalg.norm(wrong.pivot_m - real.pivot_m) > 0.01
    assert np.allclose(lever_center_at(wrong, wrong_rad), center)
    seen_arm_m = lever_center_at(real, true_rad) - real.pivot_m
    found, angle = align_to_measurement(spec, center, seen_arm_m, OPTIONS)
    assert np.allclose(found.pivot_m, align_at_angle(spec, center, angle, OPTIONS).pivot_m)


@pytest.mark.parametrize('start_deg', [16.0, 23.0, 39.0, 53.0])
def test_low_valve_closes_again_from_a_partial_angle(start_deg):
    """덜 잠긴 각도(2026-12-21 실패 각도)에서 다시 잡고 0° 까지 돌리는 경로가 있고 탱크에 닿지 않는다."""
    from solvent.arm.valve_operate_plan import side_spec
    spec = side_spec(VALVES[LOW])
    base = _base(spec)
    gap = gap_function(ARM, base, obstacles(spec))
    plan = plan_operate(ARM, spec, base, HOME, HOME, math.radians(start_deg), 0.0, OPTIONS)
    for index, (_, path, _) in enumerate(plan.stages):
        for a, b in zip(path[:-1], path[1:]):
            assert min(gap(a + (b - a) * k / 10, index == 1) for k in range(11)) > 0.0
