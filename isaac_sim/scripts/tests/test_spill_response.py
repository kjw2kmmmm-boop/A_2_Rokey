"""오염 대응 좌표 계약을 Isaac 없이 검증한다."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from spill_response import cleaning_bounds, region_bounds


def region(x_min, y_min, x_max, y_max):
    """테스트용 SpillRegion과 동일한 필드를 만든다."""
    return SimpleNamespace(x_min_m=x_min, y_min_m=y_min, x_max_m=x_max, y_max_m=y_max)


def test_detected_regions_are_transformed_to_rotated_base():
    """이벤트 중심 대신 손목 카메라가 반환한 범위를 베이스 좌표로 변환한다."""
    actual = cleaning_bounds([region(1.9, 3.8, 2.1, 4.0), region(1.8, 4.0, 2.0, 4.1)],
                             (2.0, 3.0, math.pi / 2))
    np.testing.assert_allclose(actual, ((0.8, 1.1), (-0.1, 0.2)))


@pytest.mark.parametrize('regions', [[], [region(1, 0, 0, 1)], [region(0, 0, math.nan, 1)]])
def test_invalid_regions_are_rejected(regions):
    """청소 경로에 유효하지 않은 검출값이 전달되지 않는다."""
    with pytest.raises(ValueError):
        region_bounds(regions)


def test_detected_region_can_drive_existing_grasp_and_sweep_plan():
    """손목 검출 영역으로 기존 파지·청소 경로를 생성한다."""
    import spill_physical_plan as planner

    from spill_response import DOCK_CENTER_XY_M

    holster = planner.HolsterGeometry(center_xy_m=DOCK_CENTER_XY_M)
    params = planner.CleanParams(holster=holster)
    params.area_x_m, params.area_y_m = cleaning_bounds(
        [region(10.28, 4.88, 10.52, 5.12)], (10.4, 4.2, math.pi / 2))
    model = planner.ArmModel(planner.default_mount(), planner.default_m0609_joints(),
                             params.tcp_offset_m)
    home = np.array([0.0, -0.785, -0.785, 0.0, -1.571, 0.0])
    plan = planner.plan_cleaning(model, params, start_q=home)
    np.testing.assert_allclose(plan.segments[0].q[0], home)
    cleaning = [segment for segment in plan.segments if segment.cleaning]
    assert cleaning and all(segment.gripper_closed for segment in cleaning)
    report = planner.clearance_report(model, plan, params)
    assert report['floor_clearance_m'] >= 0
    assert report['deck_clearance_m'] >= 0


def test_task_manager_request_and_result_over_ros():
    """기존 ROS 메시지와 서비스로 청소 요청과 성공·실패 결과를 왕복한다."""
    import asyncio
    import time

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from solvent.task_manager import ros_names
    from solvent_interfaces.msg import SafetyAction
    from solvent_interfaces.srv import LeakReport, VerifyArea

    from spill_response import SpillResponse

    async def exercise(adapter, executor, publisher, received):
        async def spin_until(ready, timeout_sec=None, check_stop=True):
            deadline = time.monotonic() + (3.0 if timeout_sec is None else timeout_sec)
            while not ready():
                executor.spin_once(timeout_sec=0)
                if time.monotonic() >= deadline:
                    raise TimeoutError('ROS 왕복 대기')
                await asyncio.sleep(0.01)

        adapter._wait = spin_until
        await spin_until(lambda: publisher.get_subscription_count() > 0)
        prefix = 'run/spill-event/e1/start_cleaning/spill'
        for identifier in ('bad', prefix + '/a1', prefix + '/a1', prefix + '/a2'):
            action = SafetyAction(action_id=identifier, incident_id='spill-event', target='spill',
                                  kind=SafetyAction.KIND_START_CLEANING)
            action.header.frame_id = 'map'
            publisher.publish(action)
        await spin_until(lambda: set(adapter.requests) == {1, 2})
        assert adapter.event_id == 'spill-event'

        checked = VerifyArea.Response(success=True, verdict=VerifyArea.Response.CLEAN)
        checked.header.frame_id = 'map'
        checked.header.stamp.sec = 123
        await adapter._report(adapter.requests[1], checked)
        await adapter._report(adapter.requests[2])

        assert [(r.incident_id, r.attempt, r.verdict) for r in received] == [
            ('spill-event', 1, LeakReport.Request.VERDICT_CLEAN),
            ('spill-event', 2, LeakReport.Request.VERDICT_UNKNOWN),
        ]
        assert received[0].header.stamp.sec == 123
        assert all(r.header.frame_id == 'map' for r in received)

    context = rclpy.Context()
    rclpy.init(context=context, domain_id=122)
    executor = SingleThreadedExecutor(context=context)
    task_manager = rclpy.create_node('test_spill_task_manager', context=context)
    adapter = SpillResponse.__new__(SpillResponse)
    adapter.node = rclpy.create_node('test_spill_adapter', context=context, parameter_overrides=[
        Parameter('use_sim_time', value=False),
    ])
    adapter.event_id = adapter.event = None
    adapter.last_attempt = 0
    adapter.requests = {}
    adapter._connect_task_manager()
    received = []

    def report(request, response):
        received.append(request)
        response.accepted = True
        return response

    task_manager.create_service(LeakReport, ros_names.TASK_LEAK_REPORT_SERVICE, report)
    publisher = task_manager.create_publisher(SafetyAction, ros_names.SAFETY_ACTION_TOPIC, 10)
    executor.add_node(task_manager)
    executor.add_node(adapter.node)
    try:
        asyncio.run(exercise(adapter, executor, publisher, received))
    finally:
        executor.shutdown()
        adapter.node.destroy_node()
        task_manager.destroy_node()
        rclpy.shutdown(context=context)


def test_front_left_hose_is_anchored_at_guide_and_tool():
    """시각 호스가 C안 출구와 청소기 연결구 사이에서 이어진다."""
    import spill_physical_plan as planner
    from spill_response import FRONT_LEFT_OUTLET_M, front_left_hose

    params = planner.CleanParams()
    model = planner.ArmModel(planner.default_mount(), planner.default_m0609_joints(),
                             params.tcp_offset_m)
    joints = np.array([0.0, -0.785, -0.785, 0.0, -1.571, 0.0])
    tool = planner.rest_pose(params)
    points, tautness = front_left_hose(model, params, joints, tool, 28, None, 0., .08)
    _, _, port, _ = planner.hose_ends(params, tool)
    assert points.shape == (29, 3)
    np.testing.assert_allclose(points[0], FRONT_LEFT_OUTLET_M)
    np.testing.assert_allclose(points[-1], port)
    assert np.isfinite(points).all() and tautness < 1.0


def test_docked_tool_retains_pose_during_translation_and_turn():
    """차체가 이동·회전해도 잠긴 청소기의 상대 자세가 유지된다."""
    import spill_physical_plan as planner
    from spill_response import dock_pose_matches

    params = planner.CleanParams()
    dock_pose = planner.rest_pose(params)
    for yaw in np.linspace(0.0, math.pi / 2.0, 25):
        base_world = planner.make_pose(
            (math.sin(yaw), 1.0 - math.cos(yaw), 0.1),
            (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
        tool_world = base_world @ dock_pose
        assert dock_pose_matches(np.linalg.solve(base_world, tool_world), dock_pose,
                                 params.holster.tray_margin_m)
    assert not dock_pose_matches(np.linalg.solve(base_world, dock_pose), dock_pose,
                                 params.holster.tray_margin_m)


def test_dock_rejects_wrong_position_or_heading():
    """반납 위치 또는 방향이 잘못되면 잠금을 허용하지 않는다."""
    import spill_physical_plan as planner
    from spill_response import dock_pose_matches

    params = planner.CleanParams()
    expected = planner.rest_pose(params)
    shifted = expected.copy()
    shifted[0, 3] += params.holster.tray_margin_m + 0.001
    turned = expected @ planner.make_pose(
        (0.0, 0.0, 0.0), (math.cos(.1), 0.0, 0.0, math.sin(.1)))
    assert not dock_pose_matches(shifted, expected, params.holster.tray_margin_m)
    assert not dock_pose_matches(turned, expected, params.holster.tray_margin_m)
