"""두 도구 청소 경로 계산 테스트 (Isaac 불필요)."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

import two_tool_clean as runner
import two_tool_clean_plan as t

CELL = 0.02


def leak(center_x: float, diameter: float, center_y: float = 0.0) -> SimpleNamespace:
    """지름 diameter 원을 2 cm 격자로."""
    n = math.ceil(diameter / CELL) + 2
    edges = (np.arange(n + 1) - n / 2) * CELL
    mid = (edges[1:] + edges[:-1]) / 2
    wet = np.hypot(*np.meshgrid(mid, mid)) <= diameter / 2
    return SimpleNamespace(x_edges_m=center_x + edges, y_edges_m=center_y + edges, width=n, height=n,
                           data=wet.astype(int).ravel(), header=SimpleNamespace(frame_id='map'))


def lanes_for(grid, params) -> dict:
    """두 도구의 줄."""
    return {tool.name: t.up_down_lanes(grid, [(-9, -9, 9, 9)], np.eye(4), tool, params.area_margin_m)
            for tool in t.TOOL_ORDER}


@pytest.fixture(scope='module', params=[0.5, 0.8])
def planned(request):
    """지름 50·80 cm 전체 경로 (Isaac 에서 처음 팔 자세 그대로 시작)."""
    params = t.TwoToolParams(floor_z_m=-0.026)
    model = t.default_model(params)
    grid = leak(t.stand_distance_m(request.param, params), request.param)
    start = np.radians([0.0, 0.0, 90.6, 0.0, 91.7, 0.0])
    plan, reports = t.plan_two_tool_cleaning(model, params, lanes_for(grid, params), start)
    return SimpleNamespace(params=params, model=model, grid=grid, plan=plan, reports=reports)


def test_right_tool_then_left_tool(planned):
    """오른쪽 청소기가 끝난 뒤 왼쪽 대걸레. 도구마다 집고, 누르고, 왕복하고, 놓는다."""
    order = [seg.tool for seg in planned.plan.segments]
    assert order == sorted(order, key=['wet_extractor', 'mop'].index)
    assert t.WET_EXTRACTOR.ball_rest_m[1] < 0 < t.MOP.ball_rest_m[1]
    for name in ('wet_extractor', 'mop'):
        names = [seg.name for seg in planned.plan.segments if seg.tool == name]
        steps = [names.index(n) for n in ('잡기', '위에서 누르기', '누른 채 눕히기', '위아래 왕복', '놓기')]
        assert steps == sorted(steps)


def test_joint_path_has_no_jumps_and_keeps_clearance(planned):
    """구간이 이어지고 관절이 튀지 않으며, 몸체·바닥·다른 도구와 틈이 있다."""
    segs = planned.plan.segments
    for a, b in zip(segs[:-1], segs[1:]):
        np.testing.assert_allclose(a.q[-1], b.q[0], atol=1e-2)
    assert max(np.abs(np.diff(seg.q, axis=0)).max() for seg in segs) < t.MAX_JOINT_JUMP_RAD
    assert all(report['min_clearance_m'] >= planned.params.min_clearance_m for report in planned.reports)


def test_strokes_go_up_and_down_on_the_floor_and_reach_45_degrees(planned):
    """왕복은 앞뒤 방향이고 헤드는 바닥에 붙어 있으며, 멀리 밀 때 실제 관절값으로 45° 다."""
    for seg in (s for s in planned.plan.segments if s.cleaning):
        tool = {x.name: x for x in t.TOOL_ORDER}[seg.tool]
        move = np.abs(np.diff(seg.tips[:, :2], axis=0)).sum(axis=0)
        assert move[0] > 3 * move[1]
        np.testing.assert_allclose(seg.tips[:, 2] - tool.ball_height_m,
                                   planned.params.floor_z_m - planned.params.press_depth_m, atol=1e-6)
        tilt = [math.degrees(math.acos(-planned.model.fk(q)[2, 2])) for q in seg.q]
        assert max(tilt) == pytest.approx(45.0, abs=0.5)
        far = seg.tips[:, 0] > 1.245
        assert np.degrees(seg.tips[far, 4]).min() == pytest.approx(45.0, abs=0.01)


def test_press_is_upright_before_leaning(planned):
    """누를 때는 손잡이가 서 있다."""
    for seg in (s for s in planned.plan.segments if s.name in ('위에서 누르기', '누르고 멈추기')):
        for q in seg.q:
            assert planned.model.fk(q)[2, 2] == pytest.approx(-1.0, abs=1e-3)


def test_head_passes_over_every_wet_cell(planned):
    """젖은 칸이 모두 두 도구의 헤드 밑을 지난다."""
    g = planned.grid
    wet = np.argwhere(np.asarray(g.data).reshape(g.height, g.width) == 1)
    cells = np.array([((g.x_edges_m[c] + g.x_edges_m[c + 1]) / 2, (g.y_edges_m[r] + g.y_edges_m[r + 1]) / 2)
                      for r, c in wet])
    for seg in (s for s in planned.plan.segments if s.cleaning):
        tool = {x.name: x for x in t.TOOL_ORDER}[seg.tool]
        depth, width = tool.stroke_head_m()
        covered = np.zeros(len(cells), bool)
        for tip in seg.tips:
            d = np.abs(cells - t.head_center(tool, tip)[:2])
            if tool is t.MOP:                                   # 바닥에 닿는 면은 지름 11.4 cm 원
                covered |= np.hypot(*d.T) <= 0.057 + CELL / 2
            else:
                covered |= (d[:, 0] <= depth / 2 + CELL / 2) & (d[:, 1] <= width / 2)
        assert covered.all(), f'{tool.name}: {(~covered).sum()} 칸을 안 지남'


def test_motion_is_smooth(planned):
    """실행할 때처럼 60 Hz 로 꺼내도 관절 속도가 한 번에 튀지 않는다 (눕히다가 뚝 끊기던 문제)."""
    p = planned.params
    q = np.array([planned.plan.sample(k / 60.0)[0] for k in range(int(planned.plan.duration_sec * 60))])
    speed = np.diff(q, axis=0) * 60
    accel = np.abs(np.diff(speed, axis=0)) * 60
    assert np.abs(speed).max() <= p.joint_speed_rad_s * 1.1
    assert accel.max() <= p.joint_accel_rad_s2 * 1.5


def test_smoothed_joints_still_hold_the_tool_on_the_path(planned):
    """매끄럽게 만든 관절값으로도 손이 계획 자리에 있고 팔의 틈이 남는다."""
    tools = {x.name: x for x in t.TOOL_ORDER}
    hand_degs = {report['tool']: report['hand_deg'] for report in planned.reports}
    for seg in (s for s in planned.plan.segments if s.tips is not None):
        tool = tools[seg.tool]
        for q, tip in list(zip(seg.q, seg.tips))[::12]:
            want = t.handle_pose(tool, tip) @ t.tcp_in_handle(tool, hand_degs[seg.tool])
            assert np.linalg.norm(planned.model.fk(q)[:3, 3] - want[:3, 3]) < 0.006, seg.name
            if seg.cleaning:
                assert t.arm_clearance(planned.model, q, planned.params.floor_z_m) >= planned.params.min_clearance_m


def test_shift_hand_moves_only_the_position(planned):
    """거치 홈에 맞출 때 손 방향은 그대로 두고 위치만 옮긴다. 홈에 넣기 바로 앞에 맞추는 구간이 있다."""
    segs = planned.plan.segments
    steps = [i for i, seg in enumerate(segs) if seg.name == t.ALIGN_STEP]
    assert len(steps) == 2
    for i in steps:
        assert segs[i + 1].name == '거치 홈에 넣기'
        before = planned.model.fk(segs[i].q[0])
        after = planned.model.fk(t.shift_hand(planned.model, segs[i].q[0], (0.01, -0.01, 0.005)))
        np.testing.assert_allclose(after[:3, 3] - before[:3, 3], (0.01, -0.01, 0.005), atol=1e-4)
        np.testing.assert_allclose(after[:3, :3], before[:3, :3], atol=1e-3)


def test_camera_faces_the_leak_and_hose_stub_faces_down(planned):
    """왕복하는 동안 손목 카메라는 손의 바깥쪽에 있고, 청소기의 호스 꼭지는 눕힐수록 로봇 쪽 아래를 본다."""
    tools = {x.name: x for x in t.TOOL_ORDER}
    for seg in (s for s in planned.plan.segments if s.cleaning):
        for q, tip in list(zip(seg.q, seg.tips))[::60]:
            assert planned.model.fk(q)[0, 1] > 0.5                       # 카메라는 link_6 의 +y 쪽에 달려 있다
            if seg.tool == 'wet_extractor':
                stub = t.handle_pose(tools[seg.tool], tip)[:3, :3] @ np.array([0.0, -1.0, 0.0])
                assert stub[0] < -0.5
                assert tip[4] < 0.1 or stub[2] < 0.0


def test_stand_distance_and_too_large_leak():
    """클수록 가까이 서고, 한 자리에서 못 닦는 크기는 거절한다."""
    params = t.TwoToolParams()
    distances = [t.stand_distance_m(d, params) for d in (0.5, 0.65, 0.8)]
    assert distances == sorted(distances, reverse=True)
    with pytest.raises(ValueError):
        t.stand_distance_m(1.2, params)


def test_out_of_reach_leak_is_refused():
    """누출이 몸체에 너무 가까우면 거절한다."""
    params = t.TwoToolParams()
    grid = leak(0.60, 0.5)
    with pytest.raises(RuntimeError, match='stand_distance_m'):
        t.plan_tool(t.default_model(params), params, t.MOP, t.WET_EXTRACTOR, lanes_for(grid, params)['mop'], t.HOME_Q)


def test_joint_x_axis_points_up():
    """헤드 수평 유지 관절의 x 축이 위를 본다 (그 축으로만 돌 수 있다)."""
    np.testing.assert_allclose(runner.X_TO_Z[:3, 0], (0, 0, 1), atol=1e-9)



@pytest.mark.parametrize('tool', t.TOOL_ORDER, ids=lambda tool: tool.name)
def test_single_tool_plan_uses_only_that_tool(tool):
    """흡입기 회차, 밀대 회차를 따로 계산할 수 있다 (가운데에 카메라 재확인)."""
    params = t.TwoToolParams(floor_z_m=-0.026)
    model = t.default_model(params)
    grid = leak(t.stand_distance_m(0.5, params), 0.5)
    start = np.radians([0.0, 0.0, 90.6, 0.0, 91.7, 0.0])
    lanes = {tool.name: lanes_for(grid, params)[tool.name]}
    plan, reports = t.plan_two_tool_cleaning(model, params, lanes, start, (tool,))
    assert [r['tool'] for r in reports] == [tool.name]
    assert {seg.tool for seg in plan.segments} == {tool.name}
    assert any(seg.cleaning for seg in plan.segments)
