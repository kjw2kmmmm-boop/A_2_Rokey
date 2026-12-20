"""
비전 노드 2개를 함께 실행: CCTV 감시(토픽) + 손목 카메라 확인(서비스).

    ros2 launch solvent vision.launch.py use_sim_time:=true    # Isaac Sim 과 함께

leak_detector    CCTV 4대를 계속 감시 → /leak_event, /leak_detector/spill
wrist_inspector  요청이 오면 손목 카메라로 확인 → /vision/verify_area
"""
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from solvent.common.constants import LIFT_LOAD_POSE_TOPIC
from solvent.common.slow_sim import parse_slow_sim, scaled_parameters


def _wrist_inspector(context) -> list:
    config = Path(get_package_share_directory('solvent')) / 'config' / 'wrist_inspector.yaml'
    slow = parse_slow_sim(LaunchConfiguration('slow_sim').perform(context))
    limits = scaled_parameters(config, ('request_timeout_sec',), slow)
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    return [Node(package='solvent', executable='wrist_inspector', name='wrist_inspector',
                 output='screen',
                 parameters=[str(config), sim_time, *([limits] if limits else [])])]


# mask_lift:=true (leak_response forklift:=isaac). Isaac forklift_full_cycle.py 가 /lift/robot_pose 를 보낸다.
# 칸 자리(lift_load): 탱크를 들고 내리는 동안 그 칸 둘레 배경을 다시 배운다. 탱크가 빠진 빈 칸·그림자가 누출로
# 잡혔다 (2026-12-17, 칸 중심에서 약 1.2 m). 운반 경로는 다시 배우지 않는다 (사용자 결정: 칸 자리만).
# 시연 배관(pipe_a, pipe_b): Isaac demo_pipe_visual.py 가 배관이 접힘 자세가 아닐 때만 그 자리를 보낸다.
# 배관이 돌아 내려오는 모습이 기준 화면과 달라 A 옆 바닥 누출로 잡혔다 (2026-12-18 108, full-cycle-spill-2).
# 연결된 동안 그 둘레(반경 약 0.8 m)는 CCTV 로 보지 않는다 (사용자 결정). 접히면 다시 본다.
PIPE_MASK_IDS = ('pipe_a', 'pipe_b')
PIPE_MASK = {key: value for robot_id in PIPE_MASK_IDS for key, value in (
    (f'robot_mask.{robot_id}.radius_m', 0.8),     # Isaac 이 보내는 원 중심에서 배관 끝까지 0.64 m + 여유
    (f'robot_mask.{robot_id}.height_m', 1.8),     # 배관 높이 1.25~1.6 m
    (f'robot_mask.{robot_id}.wait_at_start', False))}
LIFT_MASK = {'robot_mask.robot_ids': ['master', 'lift', 'lift_load', *PIPE_MASK_IDS],
             **PIPE_MASK,
             # 몸통 원점에서 든 탱크 뒤까지 약 2.2 m, 뒤 끝 0.71 m, 반폭 0.45 m (1.6 m 는 탱크 뒤가 누출로 잡힘).
             # 원점 중심 반경 2.4 m 는 뒤·옆까지 너무 넓어 대기 위치 옆 누출(S_2 앞)을 가렸다 (2026-12-18).
             # 중심을 앞(포크 쪽, 몸통 -X = yaw+pi)으로 0.6 m 옮기고 반경 2.0 m: 뒤 끝 1.31 m, 탱크 끝 1.6 m.
             # 1.0 m/1.8 m 는 시작 때 지게차 꽁무니가 배경에 들어가 출발하자 누출로 잡혔다 (2026-12-18)
             'robot_mask.lift.radius_m': 2.0,
             'robot_mask.lift.forward_offset_m': 0.6,
             'robot_mask.lift.forward_yaw_offset_rad': math.pi,
             'robot_mask.lift_load.topic': LIFT_LOAD_POSE_TOPIC,
             'robot_mask.lift_load.radius_m': 1.3, 'robot_mask.lift_load.height_m': 2.0,
             'robot_mask.lift_load.forget_background': True}


def _leak_detector(context) -> list:
    config = os.path.join(get_package_share_directory('solvent'), 'config', 'leak_detector.yaml')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    mask_lift = LaunchConfiguration('mask_lift').perform(context).lower() == 'true'
    return [Node(package='solvent', executable='leak_detector', name='leak_detector', output='screen',
                 parameters=[config, sim_time, {'publish_ui_topics': True},
                             *([LIFT_MASK] if mask_lift else [])])]


def generate_launch_description() -> LaunchDescription:
    """두 노드를 띄운다. 하나가 멈춰도 다른 하나는 계속 돈다."""
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('mask_lift', default_value='false',
                              description='true 면 지게차(/lift/robot_pose) 자리도 누출 감시에서 가린다'),
        OpaqueFunction(function=_leak_detector),
        DeclareLaunchArgument('slow_sim', default_value='1.0',
                              description='시뮬레이션이 실제보다 몇 배 느린지. 실제 시간 제한에 곱한다 (1 이상)'),
        OpaqueFunction(function=_wrist_inspector),
    ])
