"""
1차 통합을 Isaac 없이 실행한다: task_manager + mock_world.

  ros2 launch solvent phase1_mock.launch.py
  ros2 service call /task_manager/start std_srvs/srv/Trigger
  ros2 service call /mock_world/inject_leak std_srvs/srv/Trigger      # 유출 발생
  ros2 service call /task_manager/approve_recovery std_srvs/srv/Trigger  # 청소 후 복구 승인
  ros2 topic echo /task_manager/safety_status

Isaac을 쓸 때는 mock_world 대신 Isaac 쪽 브리지를 띄우고 task_manager만 실행한다.
시간 기준: Mock은 wall time(use_sim_time:=false, 기본). Isaac 연동은 모든 노드를
use_sim_time:=true로 띄워 /clock(Isaac 시뮬레이션 시간)에 맞춘다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    config = os.path.join(get_package_share_directory('solvent'), 'config',
                          'task_manager.yaml')
    time_scale = LaunchConfiguration('time_scale')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = ParameterValue(use_sim_time, value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('time_scale', default_value='5.0',
                              description='Mock 세계 가상 시간 배속'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='/clock 사용 여부 (Mock은 false, Isaac은 true)'),
        Node(package='solvent', executable='task_manager', name='task_manager',
             output='screen', parameters=[config, {'use_sim_time': sim_time}]),
        Node(package='solvent', executable='mock_world', name='mock_world',
             output='screen',
             parameters=[{'time_scale': time_scale, 'use_sim_time': sim_time}]),
    ])
