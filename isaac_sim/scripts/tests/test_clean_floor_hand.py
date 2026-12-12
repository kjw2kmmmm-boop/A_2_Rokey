"""
clean_floor_plan 의 손(Allegro Hand)·흡입기·거치대·호스·청소 경로 계산 테스트 (일반 python3 + numpy + pytest).

실행: cd isaac_sim/scripts && python3 -m pytest tests -q
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import clean_floor_plan as plan_lib  # noqa: E402


def test_axis_vector():
    assert np.allclose(plan_lib.axis_vector('-x'), [-1, 0, 0])
    assert np.allclose(plan_lib.axis_vector(' +Z '), [0, 0, 1])
    for bad in ('x', '+w', '++x', ''):
        with pytest.raises(ValueError):
            plan_lib.axis_vector(bad)


def test_hand_tcp_follows_planner_convention():
    tcp = plan_lib.hand_tcp_in_palm('-x', '+y', (-0.045, 0.0, 0.03))
    rot = tcp[:3, :3]
    assert np.allclose(rot.T @ rot, np.eye(3))
    assert np.isclose(np.linalg.det(rot), 1.0)
    assert np.allclose(rot[:, 2], [-1, 0, 0])      # z = 손바닥이 바라보는 방향 (다가가는 방향)
    assert np.allclose(rot[:, 1], [0, 1, 0])       # y = 손잡이 축
    assert np.allclose(tcp[:3, 3], [-0.045, 0.0, 0.03])


def test_hand_tcp_rejects_parallel_axes():
    with pytest.raises(ValueError):
        plan_lib.hand_tcp_in_palm('+x', '-x', (0, 0, 0))


def test_connected_bodies_stops_at_arm():
    pairs = [('link_5', 'link_6'), ('link_6', 'palm'), ('palm', 'index_0'), ('index_0', 'index_1'),
             ('base', 'link_5')]
    found = plan_lib.connected_bodies(pairs, 'link_6', blocked={'link_5', 'base'})
    assert found == {'link_6', 'palm', 'index_0', 'index_1'}


def test_chain_transform_both_directions():
    a_to_b = plan_lib.make_pose((0.0, 0.0, 0.1))
    c_to_b = plan_lib.make_pose((0.05, 0.0, 0.0))            # 관절이 c → b 방향으로 정의된 경우
    edges = [('a', 'b', a_to_b), ('c', 'b', c_to_b)]
    a_to_c = plan_lib.chain_transform(edges, 'a', 'c')
    assert np.allclose(a_to_c, a_to_b @ np.linalg.inv(c_to_b))
    assert np.allclose(plan_lib.chain_transform(edges, 'a', 'a'), np.eye(4))
    assert plan_lib.chain_transform(edges, 'a', 'missing') is None


def test_hand_joint_targets_rules_and_limits():
    limits = {'thumb_joint_0': (15.0, 80.0), 'thumb_joint_1': (-10.0, 66.0),
              'index_joint_0': (-27.0, 27.0), 'index_joint_1': (-11.0, 92.0), 'other': (5.0, 10.0)}
    rules = [('thumb_joint_0', 90.0), ('thumb_joint_.*', 40.0), ('.*_joint_0', 0.0), ('.*_joint_.*', 55.0)]
    got = plan_lib.hand_joint_targets(limits, rules)
    assert got == {'thumb_joint_0': 80.0,      # 상한으로 잘림
                   'thumb_joint_1': 40.0,
                   'index_joint_0': 0.0,
                   'index_joint_1': 55.0,
                   'other': 5.0}               # 맞는 규칙 없음 → 0° → 하한으로 잘림


def test_arm_model_tcp_pose_option():
    joints, mount = plan_lib.default_m0609_joints(), plan_lib.default_mount()
    q = [0.1, -0.3, 1.2, 0.2, 0.9, -0.4]
    old = plan_lib.ArmModel(mount, joints, 0.15)
    same = plan_lib.ArmModel(mount, joints, tcp_pose=plan_lib.make_pose((0.0, 0.0, 0.15)))
    assert np.allclose(old.fk(q), same.fk(q))           # 기존 동작 유지
    custom = plan_lib.make_pose((0.01, 0.02, 0.2))
    model = plan_lib.ArmModel(mount, joints, tcp_pose=custom)
    assert np.allclose(model.fk(q), model.link_frames(q)[6] @ custom)


# ── 흡입기·거치대 ──
def test_grip_block_is_on_top_above_center_of_mass():
    geom = plan_lib.ToolGeometry()
    names = {part[0]: part for part in geom.parts()}
    assert np.isclose(names['GripBlock'][3][2], geom.grasp_m)
    assert np.isclose(geom.length_m, geom.grasp_m + geom.grip_block_m[2] / 2)        # 손잡이가 맨 위
    assert geom.center_of_mass_m < geom.grasp_m                     # 매달린 모양 (위에서 잡아도 비트는 힘 없음)
    assert np.isclose(geom.mass_kg, sum(m for _, m in geom.group_mass_kg))
    assert set(plan_lib.TOOL_PART_GROUPS) == set(names)


def test_gripper_lips_hold_block_and_open_fingers_clear_it():
    geom = plan_lib.ToolGeometry()
    grip = plan_lib.GripperGeometry()
    half_width = geom.grip_block_m[1] / 2                           # 손가락이 집는 방향 = 도구 y
    lip_inner = half_width - grip.lip_m[0]
    assert lip_inner > geom.grip_neck_m[1] / 2                      # 턱이 목에 닿지 않는다
    assert lip_inner < half_width                                   # 턱이 손잡이 아래로 걸린다 (빠지지 않음)
    assert grip.open_m / 2 - grip.lip_m[0] > half_width              # 벌리면 턱이 손잡이를 지나간다
    assert grip.open_m <= grip.stroke_m
    expected = grip.palm_size_m[2] + grip.finger_m[2] - grip.lip_m[1] - grip.lip_gap_m - geom.grip_block_m[2] / 2
    assert np.isclose(grip.tcp_offset_m(geom), expected)
    assert np.isclose(plan_lib.CleanParams().tcp_offset_m, expected)


def test_tcp_rotation_points_down_along_heading():
    for heading in ((1.0, 0.0), (0.0, -1.0), (0.6, 0.8)):
        rot = plan_lib.tcp_rotation(np.array(heading))
        assert np.allclose(rot.T @ rot, np.eye(3))
        assert np.isclose(np.linalg.det(rot), 1.0)
        assert np.allclose(rot[:, 2], [0, 0, -1])                   # 위에서 아래로 잡는다
        assert np.allclose(rot[:2, 1], np.array(heading) / np.linalg.norm(heading))


def test_center_of_mass_follows_group_masses():
    parts = [('Head', 'cube', (0.1, 0.1, 0.1), (0, 0, 0.0), None, True, 'body'),
             ('Wand', 'cylinder', (0.01, 1.0), (0, 0, 1.0), None, True, 'metal')]
    assert np.isclose(plan_lib.tool_center_of_mass_z(parts, {'head': 1.0, 'wand': 3.0}), 0.75)


def test_hose_port_is_on_wand_side_below_grip():
    geom = plan_lib.ToolGeometry()
    root, end, direction = plan_lib.hose_port_in_tool(geom)
    assert np.isclose(np.linalg.norm(direction), 1.0)
    assert np.isclose(np.linalg.norm(end - root), geom.hose_cuff_m[1])
    assert np.allclose(direction, plan_lib.axis_vector(geom.hose_cuff_axis))
    assert end[2] < geom.wand_top_m                                 # 손가락이 내려오는 손잡이보다 아래
    for axis in ('+x', '-x', '+y', '-y'):
        other = plan_lib.ToolGeometry(hose_cuff_axis=axis)
        cuff = [part for part in other.parts() if part[0] == 'HoseCuff'][0]
        root, end, direction = plan_lib.hose_port_in_tool(other)
        assert np.allclose(direction, plan_lib.axis_vector(axis))
        assert np.allclose(cuff[3], (root + end) / 2)              # 그리는 관과 호스 끝 위치가 같다
    with pytest.raises(ValueError):
        plan_lib.hose_port_in_tool(plan_lib.ToolGeometry(hose_cuff_axis='+z'))


def test_rest_pose_is_upright_in_tray():
    p = plan_lib.CleanParams()
    rest = plan_lib.rest_pose(p)
    assert np.allclose(rest[:3, 2], [0, 0, 1])                  # 세워 둠
    assert np.allclose(rest[:2, 3], p.holster.center_xy_m)
    assert np.isclose(rest[2, 3], p.deck_top_m + p.holster.tray_floor_m)
    assert np.allclose(rest[:2, 0], plan_lib.holster_approach(p))   # 헤드 폭 = 다가가는 방향


def test_holster_fits_on_deck():
    p = plan_lib.CleanParams()
    (x0, y0), (x1, y1) = plan_lib.holster_footprint_xy(p)
    hx, hy = p.deck_half_m
    assert -hx < x0 < x1 < hx and -hy < y0 < y1 < hy


def test_tool_in_tcp_frame_is_rotation():
    t = plan_lib.tool_in_tcp_frame(plan_lib.CleanParams())
    assert np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3))
    assert np.isclose(np.linalg.det(t[:3, :3]), 1.0)


# ── 호스 ──
@pytest.mark.parametrize('end', [(-0.30, 0.16, 1.0), (1.0, 0.0, 0.40), (0.6, -0.3, 1.2)])
def test_hose_points_connect_both_ends_and_stay_out_of_body(end):
    p = plan_lib.CleanParams()
    inlet, inlet_dir = plan_lib.deck_inlet(p)
    pts, tautness = plan_lib.hose_points(inlet, inlet_dir, end, (0, 1, 0), p.hose_length_m, 28, p)
    assert np.allclose(pts[0], inlet) and np.allclose(pts[-1], end)
    assert tautness < 1.0
    hx, hy = p.deck_half_m
    on_deck = (np.abs(pts[:, 0]) < hx) & (np.abs(pts[:, 1]) < hy)
    assert np.all(pts[on_deck, 2] >= p.deck_top_m + p.hose_radius_m - 1e-9)
    assert np.all(pts[:, 2] >= p.floor_z_m + p.hose_radius_m - 1e-9)
    assert plan_lib._polyline_length(pts) <= p.hose_length_m * 1.02   # 늘어나지 않음


def test_hose_is_pushed_out_of_obstacle():
    p = plan_lib.CleanParams()
    start, end = np.array([0.0, 0.0, 1.2]), np.array([0.6, 0.0, 1.2])
    pole = [(np.array([0.3, 0.02, 0.8]), np.array([0.3, 0.02, 1.6]), 0.08)]   # 두 끝 사이를 막은 기둥 (살짝 비낌)
    free, _ = plan_lib.hose_points(start, (1, 0, 0), end, (-1, 0, 0), 0.7, 28, p)
    assert plan_lib.hose_capsule_clearance(free, pole) < 0                 # 그냥 그리면 기둥을 뚫는다
    pts, _ = plan_lib.hose_points(start, (1, 0, 0), end, (-1, 0, 0), 0.7, 28, p, pole)
    # 곡면을 원기둥 마디(약 2.4 cm)로 끊어 그려 생기는 차이만 허용 (호스 반지름 1.6 cm 보다 작게)
    assert plan_lib.hose_capsule_clearance(pts, pole) > -0.01
    assert np.allclose(pts[0], start) and np.allclose(pts[-1], end)


def test_smooth_hose_keeps_ends_and_moves_partly():
    p = plan_lib.CleanParams()
    old = np.linspace([0, 0, 1.0], [0.5, 0, 1.0], 5)
    new = old + [0, 0.1, 0]
    got = plan_lib.smooth_hose(old, new, 0.01, 0.08, p)
    assert np.allclose(got[[0, -1]], new[[0, -1]])
    assert 0.0 < got[2, 1] < 0.1
    assert plan_lib.smooth_hose(None, new, 0.01, 0.08, p) is new


def test_segment_matrix_maps_unit_cylinder_to_points():
    a, b = np.array([0.1, -0.2, 0.3]), np.array([0.4, 0.5, 0.1])
    m = plan_lib.segment_matrix(a, b)
    assert np.allclose((m @ [0, 0, -0.5, 1])[:3], a)
    assert np.allclose((m @ [0, 0, 0.5, 1])[:3], b)
    assert np.isclose(np.linalg.norm(m[:3, 0]), 1.0)              # 반지름 방향은 늘지 않음


def test_hose_reel_pays_out_only_what_is_needed():
    p = plan_lib.CleanParams()
    near = plan_lib.hose_paid_out_m((0, 0, 0), (0.2, 0, 0), p)
    assert np.isclose(near, 0.2 * p.hose_slack_ratio + p.hose_slack_extra_m)
    assert plan_lib.hose_paid_out_m((0, 0, 0), (5.0, 0, 0), p) == p.hose_length_m   # 전체 길이를 넘지 않음


# ── 전체 청소 경로 (기본 M0609 값, 데모 그리퍼 TCP) ──
@pytest.fixture(scope='module')
def full_plan():
    params = plan_lib.CleanParams()
    model = plan_lib.ArmModel(plan_lib.default_mount(), plan_lib.default_m0609_joints(), params.tcp_offset_m)
    return model, params, plan_lib.plan_cleaning(model, params)


def test_plan_keeps_tool_upright_and_clear(full_plan):
    model, p, plan = full_plan
    assert plan.worst_ik_error_m < 2e-3
    report = plan_lib.clearance_report(model, plan, p, samples=400)
    assert report['max_tilt_deg'] < 0.5                          # 뒤집거나 기울이지 않음
    assert report['deck_clearance_m'] > 0.0
    assert report['floor_clearance_m'] > 0.005
    assert report['holster_penetration_m'] <= 0.0


def test_plan_sweep_covers_puddle_area(full_plan):
    model, p, plan = full_plan
    xs, ys = np.meshgrid(np.arange(0.75, 1.051, 0.02), np.arange(-0.20, 0.201, 0.02))   # 데모 웅덩이 범위
    grid = np.column_stack([xs.ravel(), ys.ravel()])
    covered = np.zeros(len(grid), bool)
    for seg in plan.segments:
        if seg.cleaning:
            for q in seg.q:
                covered |= plan_lib.head_covers(plan_lib.tool_pose(model, plan, q), grid, p.tool)
    assert covered.all()


def test_plan_hose_avoids_arm(full_plan):
    model, p, plan = full_plan
    report = plan_lib.hose_report(model, plan, p, samples=80)
    assert report['tautness'] < 0.9
    assert report['min_clearance_m'] > 0.0
    assert report['paid_out_m'][1] < p.hose_length_m


def test_plan_tool_acceleration_is_limited(full_plan):
    model, p, plan = full_plan
    dt = 1.0 / 60.0
    times = np.arange(0.0, plan.duration_sec, dt)
    samples = [plan.sample(t) for t in times]
    pos = np.array([plan_lib.nozzle_position(model, plan, q) for q, _ in samples])
    held = np.array([seg.tool_attached for _, seg in samples])[1:-1]
    acc = np.diff(pos, 2, axis=0) / dt ** 2
    window = np.ones(6) / 6.0                                     # 0.1 s 평균 (경유점 사이 미세한 꺾임 제외)
    smooth = np.column_stack([np.convolve(acc[:, i], window, 'same') for i in range(3)])
    assert np.linalg.norm(smooth, axis=1)[held].max() < p.max_cart_accel_mps2 * 1.1


def test_sample_stops_only_at_turns():
    q = np.array([[0.0] * 6, [1.0] + [0.0] * 5, [2.0] + [0.0] * 5, [3.0] + [0.0] * 5])
    seg = plan_lib.Segment('test', q, np.array([0.0, 1.0, 1.0, 1.0]), False, False)
    plan = plan_lib.Plan([seg], np.eye(4), np.eye(4))
    mid = plan.sample(1.5)[0][0]
    assert 1.0 < mid < 2.0 and np.isclose(mid, 1.5)              # 가운데는 멈추지 않고 지나감 (대칭)
    speed_mid = (plan.sample(1.51)[0][0] - plan.sample(1.49)[0][0]) / 0.02
    assert speed_mid > 1.2                                        # 평균 속도 1 보다 빠름 (끝에서만 느림)
    stopped = plan_lib.Plan([plan_lib.Segment('test', q, seg.dt, False, False, stops=(2,))], np.eye(4), np.eye(4))
    assert abs(stopped.sample(2.01)[0][0] - stopped.sample(1.99)[0][0]) < 0.01   # 멈추는 점에서는 속도 0 근처
