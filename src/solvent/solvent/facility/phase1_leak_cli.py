"""
phase1_leak: 1차 통합 시험 누출을 만든다 (/leak_scenario/inject 호출). 따옴표 없이 쓸 수 있게 한 명령.

    ros2 run solvent phase1_leak                 # 주입 A 앞, 지름은 leak_scenario 기본값
    ros2 run solvent phase1_leak --tank N_3 --diameter 0.24
    ros2 run solvent phase1_leak --clear         # 만든 누출 치우기

만들기 전에 clean_work_pose 로 그 위치에 수직 흡입 청소 자리가 있는지 미리 계산해 알려 준다.
이 계산은 facility_slots.yaml(USD 좌표)과 map 좌표가 같다고 보고 한다 [둘의 정합은 아직 확인 안 됨].
"""
import argparse
import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import rclpy
from solvent.common.constants import LEAK_CLEAR_SERVICE, LEAK_INJECT_SERVICE
from solvent.nav.clean_work_pose import (
    obstacles_from_slots, options_from_params, plan_work_poses, SpillEstimate,
)
from solvent_interfaces.srv import InjectLeak
from std_srvs.srv import Trigger
import yaml

SERVICE_TIMEOUT_SEC = 5.0
CALL_TIMEOUT_SEC = 6.0       # leak_scenario 의 reply_timeout_sec(4 s) 보다 길게


def _config(name: str) -> dict:
    path = Path(get_package_share_directory('solvent')) / 'config' / name
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def preview(tank_id: str, diameter_m: float) -> str:
    """시험 누출 위치에서 청소 자리를 계산해 한 줄로 돌려준다."""
    scenario = _config('leak_scenario.yaml')['leak_scenario']['ros__parameters']
    if tank_id not in scenario['tank_ids']:
        return f'{tank_id} 는 leak_scenario.yaml 에 없음 (가능: {scenario["tank_ids"]})'
    index = scenario['tank_ids'].index(tank_id)
    center = (float(scenario['spill_x_m'][index]), float(scenario['spill_y_m'][index]))
    params = _config('clean_work_pose.yaml')['clean_work_pose']['ros__parameters']
    slots = _config('facility_slots.yaml')['slots']
    plan = plan_work_poses(SpillEstimate(center, diameter_m / 2.0),
                           obstacles_from_slots(slots, params['ibc_half_size_m']),
                           robot_xy=(1.0, 6.0), options=options_from_params(params))
    if not plan.poses:
        return f'누출 ({center[0]:.2f}, {center[1]:.2f}) m: 청소 자리 없음 — {plan.reason}'
    best = plan.poses[0]
    return (f'누출 ({center[0]:.2f}, {center[1]:.2f}) m 지름 {diameter_m:.2f}: 청소 자리 '
            f'({best.x_m:.2f}, {best.y_m:.2f}) m, {math.degrees(best.yaw_rad):.0f}°, '
            f'차체-오염 {best.body_spill_gap_m:.2f} m, 물체 여유 {best.obstacle_clearance_m:.2f} m')


def _call(node, client, request):
    if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SEC):
        raise RuntimeError(f'{client.srv_name} 서비스 없음 (leak_response launch 를 먼저 켠다)')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT_SEC)
    if not future.done():
        raise RuntimeError(f'{client.srv_name} 응답 없음 ({CALL_TIMEOUT_SEC} s)')
    return future.result()


def main(args=None) -> int:
    """인자를 읽어 누출을 만들거나 치운다. 성공 0, 실패 1."""
    parser = argparse.ArgumentParser(description='1차 통합 시험 누출 만들기')
    parser.add_argument('--tank', default='A', help='leak_scenario.yaml 의 tank_ids (기본 A)')
    parser.add_argument('--diameter', type=float, default=0.0, help='지름 m (0 이면 기본값)')
    parser.add_argument('--clear', action='store_true', help='만든 누출 치우기')
    options, ros_args = parser.parse_known_args(args if args is not None else sys.argv[1:])
    rclpy.init(args=ros_args)
    node = rclpy.create_node('phase1_leak')
    try:
        if options.clear:
            client = node.create_client(Trigger, LEAK_CLEAR_SERVICE)
            result = _call(node, client, Trigger.Request())
            node.get_logger().info(f'치우기: {result.success} {result.message}')
            return 0 if result.success else 1
        diameter = options.diameter or float(
            _config('leak_scenario_suction.yaml')['leak_scenario']['ros__parameters']
            ['default_diameter_m'])
        node.get_logger().info(f'미리 계산: {preview(options.tank, diameter)}')
        request = InjectLeak.Request(tank_id=options.tank, diameter_m=float(options.diameter))
        result = _call(node, node.create_client(InjectLeak, LEAK_INJECT_SERVICE), request)
        log = node.get_logger().info if result.success else node.get_logger().error
        log(f'누출 만들기: {result.success} {result.message} ({result.x_m:.2f}, {result.y_m:.2f}) m')
        return 0 if result.success else 1
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
