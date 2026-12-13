"""
마스터 로봇 팔 노드(arm_control) 실행: 누출 확인 자세, 접기, 바닥 닦기, 밸브 잠그기.

    ros2 launch solvent arm_control.launch.py    # Isaac Sim (use_sim_time 기본 true)
    ros2 launch solvent arm_control.launch.py clean_server:=false   # 청소는 suction_clean 이 받을 때

amr_control 과 같은 팔을 움직이므로 둘을 같이 켜지 않는다.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _parameters(file_name: str, node_name: str) -> dict:
    """설정 파일에서 이 노드가 쓸 값만. 같은 값을 여러 yaml 에 복사하지 않으려고 여기서 읽는다."""
    path = Path(get_package_share_directory('solvent')) / 'config' / file_name
    data = yaml.safe_load(path.read_text(encoding='utf-8'))[node_name]['ros__parameters']
    return {key: value for key, value in data.items() if not isinstance(value, dict)}


def generate_launch_description() -> LaunchDescription:
    """arm_control 노드를 띄운다."""
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('clean_server', default_value='true', description='true | false'),
        Node(package='solvent', executable='arm_control', name='arm_control_node', output='screen',
             parameters=[_parameters('amr_control.yaml', 'amr_control_node'),
                         _parameters('leak_inspect.yaml', 'leak_inspect'),
                         _parameters('clean_area.yaml', 'clean_area'),
                         _parameters('arm_control.yaml', 'arm_control_node'),
                         {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                         value_type=bool),
                          'clean_server_enabled': ParameterValue(
                              LaunchConfiguration('clean_server'), value_type=bool)}]),
    ])
