"""
arm_control_node 의 밸브 열기·잠그기를 가짜 로봇(관절·손잡이·손목 카메라)과 함께 ROS 로 돌려 보는 시험.

로봇은 정지점에서 벗어나 서 있고 탱크도 설정값에서 밀려 있다. 손잡이를 실제로 물었을 때만 밸브 각도가 바뀐다.
"""
from dataclasses import fields, replace
import math
import os
from pathlib import Path
import threading
import time

import numpy as np
import pytest
from solvent.arm.valve_operate_plan import (
    lever_center_at, load_operate_specs, load_tank_places, side_spec, spec_at_place,
)
import yaml

rclpy = pytest.importorskip('rclpy')
from fake_valve_robot import FakeRobot, robot_pose  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from rclpy.action import ActionClient, ActionServer, GoalResponse  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from solvent_interfaces.action import CloseValve  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / 'config'
LOW, TOP = 'IBC_North_2_Outlet', 'IBC_South_3_Top'


def _params(file_name: str, node: str) -> dict:
    data = yaml.safe_load((CONFIG / file_name).read_text(encoding='utf-8'))[node]['ros__parameters']
    return {key: value for key, value in data.items() if not isinstance(value, dict)}


def _run(valve_id: str, action: str, start_deg: float, camera: bool = True, place: str = '',
         navigate: bool = False, approach: str = 'side', mute: tuple = (0, 0.0), stuck_drives: int = 0,
         extra: dict = None, tank_shift_m: tuple = (0.04, -0.03, 0.0),
         base_offset: tuple = (0.05, -0.03, 4.0), drive_base: bool = False,
         lever_stop_deg: float = None, nav_rejects: int = 0) -> tuple:
    """(액션 결과, 가짜 로봇). 로봇은 정지점에서, 탱크는 설정 자리에서 벗어나 있다."""
    from solvent.arm.arm_control_node import ArmControlNode
    from rclpy.parameter import Parameter
    params = {**_params('amr_control.yaml', 'amr_control_node'), **_params('leak_inspect.yaml', 'leak_inspect'),
              **_params('clean_area.yaml', 'clean_area'), **_params('arm_control.yaml', 'arm_control_node'),
              'use_sim_time': False, 'valves_file': str(CONFIG / 'valves.yaml'), 'max_joint_speed_rad_s': 6.0,
              'gripper_settle_sec': 0.3, 'settle_sec': 0.1, 'joint_states_timeout_sec': 3.0,
              'valve_approach': approach, **(extra or {})}
    params.setdefault('clean_backend', 'sweep')
    data = yaml.safe_load((CONFIG / 'valves.yaml').read_text(encoding='utf-8'))
    specs = load_operate_specs(data)
    spec = specs[valve_id]
    if place in ('A', 'B'):
        spec = spec_at_place(spec, place, load_tank_places(data, specs))
    if approach == 'side' and not spec.is_top:
        spec = side_spec(spec)       # 노드와 같은 정지점 근처에 세운다
    shift = np.array(tank_shift_m, float)
    real = replace(spec, **{item.name: getattr(spec, item.name) + shift for item in fields(spec)
                            if item.name in ('pivot_m', 'lever_center_m', 'grip_m', 'boxes_m')})
    base = robot_pose(spec.stop[0] + base_offset[0], spec.stop[1] + base_offset[1],
                      math.degrees(spec.stop[2]) + base_offset[2])
    rclpy.init(args=['--ros-args', *(part for name, value in params.items()
                                     for part in ('-p', f'arm_control_node:{name}:={_text(value)}'))],
               domain_id=90 + os.getpid() % 10)
    robot = FakeRobot(real, base, math.radians(start_deg))
    robot.camera_on, robot.place = camera, place
    robot.mute_after, robot.mute_sec = mute
    robot.stuck_until_drives = stuck_drives
    robot.drive_base = drive_base
    robot.lever_stop_rad = None if lever_stop_deg is None else math.radians(lever_stop_deg)
    node = ArmControlNode()
    assert node.get_parameter('use_sim_time').type_ == Parameter.Type.BOOL
    client = ActionClient(robot, CloseValve, action)
    robot.stops, robot.nav_asked = [], 0

    def nav_goal(_request) -> GoalResponse:
        """가짜 Nav2: 처음 nav_rejects 번은 활성화 전처럼 목표를 거절한다."""
        robot.nav_asked += 1
        return GoalResponse.REJECT if robot.nav_asked <= nav_rejects else GoalResponse.ACCEPT

    def drive(handle) -> NavigateToPose.Result:
        """가짜 Nav2: 목표를 적고, 처음(밸브 앞)은 조금 어긋나게, 다음은 정확히 옮긴다."""
        at = handle.request.pose.pose.position
        robot.stops.append((at.x, at.y))
        if len(robot.stops) > 1:
            moved = robot.base.copy()
            moved[:2, 3] = at.x, at.y
            robot.base = moved
        handle.succeed()
        return NavigateToPose.Result()
    server = None
    if navigate:
        server = ActionServer(robot, NavigateToPose, node.nav_action_name, drive,
                              goal_callback=nav_goal)
    executor = MultiThreadedExecutor(num_threads=6)
    for item in (robot, node):
        executor.add_node(item)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        assert client.wait_for_server(timeout_sec=10.0)
        handle = _wait(client.send_goal_async(CloseValve.Goal(valve_id=valve_id, navigate=navigate)), 10.0)
        assert handle.accepted
        return _wait(handle.get_result_async(), 150.0).result, robot
    finally:
        executor.shutdown(timeout_sec=5.0)
        del server
        rclpy.try_shutdown()


def _text(value) -> str:
    if isinstance(value, bool):
        return str(value).lower()
    return f"'{value}'" if isinstance(value, str) else str(value)


def _wait(future, timeout_sec: float):
    deadline = time.monotonic() + timeout_sec
    while not future.done():
        assert time.monotonic() < deadline, '시간 초과'
        time.sleep(0.02)
    return future.result()


@pytest.mark.parametrize('valve_id, place, action, start_deg, goal_deg', [
    (LOW, '', '/amr_control/close_valve', 90.0, 0.0),              # 누출: 보관 칸의 아래 밸브를 잠근다
    (LOW, 'N_2', '/amr_control/close_valve', 50.0, 0.0),
    (LOW, 'N_2', '/amr_control/open_valve', 0.0, 90.0),
    (TOP, 'A', '/amr_control/open_valve', 0.0, 90.0),              # 주입 전: 작업장에서 위 밸브를 연다
    (TOP, 'A', '/amr_control/close_valve', 90.0, 0.0),             # 다 넣은 뒤: 거기서 잠근다
    (TOP, 'B', '/amr_control/open_valve', 0.0, 90.0)])
def test_finds_grips_and_turns(valve_id, place, action, start_deg, goal_deg):
    result, robot = _run(valve_id, action, start_deg, place=place)
    assert result.success, result.message
    assert abs(math.degrees(robot.angle) - goal_deg) < 10.0
    assert robot.finger == 0.0                                                # 놓고 돌아왔다
    assert np.allclose(robot.q, _params('amr_control.yaml', 'amr_control_node')['home_joints_rad'], atol=0.02)


def test_already_closed_succeeds_without_moving():
    result, robot = _run(LOW, '/amr_control/close_valve', 0.0)
    assert result.success and '잠김 확인' in result.message
    assert np.allclose(robot.q, _params('amr_control.yaml', 'amr_control_node')['home_joints_rad'])


def test_no_camera_image_fails_without_gripping():
    result, robot = _run(TOP, '/amr_control/open_valve', 0.0, camera=False, place='A')
    assert not result.success and '손잡이를 찾지 못함' in result.message
    assert robot.angle == 0.0
    assert np.linalg.norm(lever_center_at(robot.spec, 0.0) - robot._grip()) > 0.2


@pytest.mark.parametrize('place, reason', [('', '어느 작업장'), ('S_3', '주입 작업장에서만'), ('carrier', '주입 작업장에서만')])
def test_top_valve_opens_only_at_a_filling_station(place, reason):
    result, robot = _run(TOP, '/amr_control/open_valve', 0.0, place=place)
    assert not result.success and reason in result.message
    assert robot.angle == 0.0


# 옆: 첫 이동은 통로 쪽 0.3 m·누출 반대쪽 0.3 m 비킨 자리, 물러나기는 정지점에서 1.05 m
@pytest.mark.parametrize('approach, step', [('front', (0.0, -1.05)), ('side', (0.75, 0.30))])
def test_backs_away_from_the_spill_after_closing(approach, step):
    """잠근 뒤 바라보던 반대쪽으로 물러난다. 정면은 통로 쪽, 옆은 통로를 따라 누출에서 먼 쪽."""
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, navigate=True, approach=approach)
    assert result.success, result.message
    (x_m, y_m), (back_x, back_y) = robot.stops
    assert np.allclose((back_x - x_m, back_y - y_m), step, atol=1e-6)


def test_waits_in_place_when_joint_states_drop_then_continues():
    """움직이는 중 관절 상태가 끊김 판정(3 s)보다 오래(4 s) 끊겨도 그 자리에서 기다렸다가 이어서 잠근다."""
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, mute=(40, 4.0))
    assert result.success, result.message
    assert robot._commands > 40 and abs(robot.angle) < 0.2


def test_backs_further_and_refolds_when_the_arm_gets_stuck_folding():
    """
    접다가 팔이 걸리면(Isaac 2026-12-17: 1번 관절 74° 에서 멈춤) 차체를 더 빼고 지금 자세에서 다시 접는다.

    가짜 로봇은 손잡이를 놓고 차체를 처음 뺀 뒤부터 두 번째로 움직일 때까지 팔이 안 움직인다 (첫 접기는 실패).
    """
    fast = {'fine_park_timeout_sec': 1.0, 'settle_timeout_sec': 1.0}
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, navigate=True, stuck_drives=2, extra=fast)
    assert result.success, result.message
    assert robot._drives == 2 and not robot._stuck


def test_gives_up_after_fold_retries():
    """다시 접어도 계속 걸리면 정해진 횟수 뒤 실패하고 그 자리에서 멈춘다."""
    fast = {'fine_park_timeout_sec': 1.0, 'settle_timeout_sec': 1.0, 'valve_fold_retries': 1}
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, navigate=True, stuck_drives=9, extra=fast)
    assert not result.success and '목표 자세에 도착하지 못함' in result.message
    assert robot._stuck and robot._drives == 2       # 처음 빼기 + 다시 접기 1번


def test_reparks_to_the_measured_handle_when_the_arm_cannot_reach():
    """
    손잡이가 설정 자리에서 10 cm 넘게 벗어나 89° 손잡이에 손이 닿지 않으면, 벗어난 만큼 차체를 옮겨 다시 잰 뒤 잠근다.

    2026-12-21 Isaac: 차체 위치 추정이 6 cm 어긋나 잰 손잡이가 (-9, +9) cm 벗어났고 경로가 없었다.
    """
    result, robot = _run(LOW, '/amr_control/close_valve', 89.0, navigate=True,
                         tank_shift_m=(-0.092, 0.091, 0.0), base_offset=(0.0, 0.0, -2.0),
                         drive_base=True)
    assert result.success, result.message
    assert abs(math.degrees(robot.angle)) < 10.0


def test_lever_stopped_at_the_goal_still_counts_as_closed():
    """레버가 목표 근처(3°)에서 막혀 팔이 덜 와도, 각도 토픽이 잠김이면 손을 놓고 성공한다 (2026-12-21 Isaac N_2)."""
    fast = {'settle_timeout_sec': 1.0}
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, lever_stop_deg=3.0, extra=fast)
    assert result.success, result.message
    assert not robot.held and abs(math.degrees(robot.angle) - 3.0) < 1.0


def test_lever_stopped_far_from_the_goal_still_fails_holding():
    """레버가 목표와 먼 곳(30°)에서 막히면 예전처럼 쥔 채 그 자리에서 멈추고 실패한다."""
    fast = {'settle_timeout_sec': 1.0}
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, lever_stop_deg=30.0, extra=fast)
    assert not result.success and '목표 자세에 도착하지 못함' in result.message
    assert robot.held


def test_waits_for_nav2_to_accept_after_startup():
    """Nav2 가 시작 직후 목표를 두 번 거절해도 다시 보내 잠근다 (2026-12-21 Isaac: bt_navigator 활성화 전)."""
    fast = {'fine_park_timeout_sec': 1.0, 'nav_reject_wait_sec': 0.2}
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, navigate=True, nav_rejects=2,
                         extra=fast)
    assert result.success, result.message
    assert robot.nav_asked >= 3


def test_gives_up_when_nav2_keeps_rejecting():
    """계속 거절하면 nav_reject_retry_sec 뒤 실패하고 팔은 움직이지 않는다."""
    fast = {'nav_reject_retry_sec': 0.5, 'nav_reject_wait_sec': 0.2}
    result, robot = _run(LOW, '/amr_control/close_valve', 90.0, navigate=True, nav_rejects=99,
                         extra=fast)
    assert not result.success and '거절' in result.message
    assert not robot.held
