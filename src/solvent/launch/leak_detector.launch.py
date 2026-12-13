"""
CV 누출 감지 노드 실행.

    ros2 launch solvent leak_detector.launch.py                     # 로그만
    ros2 launch solvent leak_detector.launch.py publish_ui:=true     # 프론트엔드 토픽도 보냄
    ros2 launch solvent leak_detector.launch.py use_sim_time:=true   # Isaac Sim 과 함께
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    config = os.path.join(get_package_share_directory('solvent'), 'config', 'leak_detector.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_ui', default_value='false',
                              description='true 면 프론트엔드용 토픽도 발행'),
        Node(
            package='solvent', executable='leak_detector', name='leak_detector', output='screen',
            parameters=[config, {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'publish_ui_topics': ParameterValue(
                    LaunchConfiguration('publish_ui'), value_type=bool),
            }],
        ),
    ])
