"""청소 전 로봇에 달아 두는 청소기 모형이 실제 도구와 같은 자리에 있는지 (Isaac 없이 계산만)."""
import clean_tool_preview
import numpy as np
import spill_physical_clean as demo
import spill_physical_plan as plan_lib
import spill_response

HOME = [0.0, -0.785, -0.785, 0.0, -1.571, 0.0]


def _shapes():
    params = plan_lib.CleanParams(holster=plan_lib.HolsterGeometry(
        center_xy_m=spill_response.DOCK_CENTER_XY_M))
    model = plan_lib.ArmModel(plan_lib.default_mount(), plan_lib.default_m0609_joints(),
                              tcp_pose=plan_lib.make_pose((0.0, 0.0, params.tcp_offset_m)))
    return params, clean_tool_preview.preview_shapes(demo, spill_response, model, params, HOME)


def test_shapes_are_usable():
    """이름이 겹치지 않고 색·모양·자세가 모두 쓸 수 있는 값이다."""
    _params, shapes = _shapes()
    assert len({name for name, *_ in shapes}) == len(shapes)
    for _name, shape, size, color, pose in shapes:
        assert shape in ('cube', 'cylinder', 'sphere') and color in demo.COLORS
        assert np.isfinite(pose).all() and min(size) > 0.0


def test_hose_reaches_the_tool_on_the_holster():
    """호스 끝이 거치대에 세운 도구의 호스 연결부에 닿는다."""
    params, shapes = _shapes()
    port = plan_lib.hose_ends(params, plan_lib.rest_pose(params))[2]
    last = [pose for name, *_rest, pose in shapes if name.startswith('Hose_')][-1]
    ends = [(last @ [0.0, 0.0, side, 1.0])[:3] for side in (-0.5, 0.5)]
    assert min(np.linalg.norm(end - port) for end in ends) < 0.02
