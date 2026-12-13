"""
비전 노드 2개를 함께 실행: CCTV 감시(토픽) + 손목 카메라 확인(서비스).

    ros2 launch solvent vision.launch.py use_sim_time:=true    # Isaac Sim 과 함께

leak_detector    CCTV 4대를 계속 감시 → /leak_event, /leak_detector/spill
wrist_inspector  요청이 오면 손목 카메라로 확인 → /vision/verify_area
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """두 노드를 띄운다. 하나가 멈춰도 다른 하나는 계속 돈다."""
    config = os.path.join(get_package_share_directory('solvent'), 'config')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='solvent', executable='leak_detector', name='leak_detector', output='screen',
             parameters=[os.path.join(config, 'leak_detector.yaml'), sim_time,
                         {'publish_ui_topics': True}]),
        Node(package='solvent', executable='wrist_inspector', name='wrist_inspector',
             output='screen',
             parameters=[os.path.join(config, 'wrist_inspector.yaml'), sim_time]),
    ])
