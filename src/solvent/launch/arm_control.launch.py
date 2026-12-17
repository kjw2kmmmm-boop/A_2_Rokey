"""
마스터 로봇 팔 노드(arm_control) 실행: 누출 확인 자세, 접기, 바닥 닦기, 밸브 잠그기.

    ros2 launch solvent arm_control.launch.py    # Isaac Sim (use_sim_time 기본 true)
    ros2 launch solvent arm_control.launch.py clean:=physical   # 도구를 실제로 집어 닦기

amr_control 과 같은 팔을 움직이므로 둘을 같이 켜지 않는다.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from solvent.common.slow_sim import parse_slow_sim, scaled_parameters
import yaml

# 실제 시간으로 재는 제한. slow_sim:=N 이면 N 배로 늘린다
SLOW_MOTION = ('motion_timeout_factor', 'settle_timeout_sec', 'joint_states_timeout_sec', 'joint_states_wait_sec',
               'valve_feedback_timeout_sec', 'tf_timeout_sec', 'nav_timeout_sec', 'valve_image_timeout_sec',
               'valve_stop_timeout_sec')
SLOW_CLEAN = ('physical_clean_timeout_sec',)


def _parameters(file_name: str, node_name: str) -> dict:
    """설정 파일에서 이 노드가 쓸 값만. 같은 값을 여러 yaml 에 복사하지 않으려고 여기서 읽는다."""
    path = Path(get_package_share_directory('solvent')) / 'config' / file_name
    data = yaml.safe_load(path.read_text(encoding='utf-8'))[node_name]['ros__parameters']
    return {key: value for key, value in data.items() if not isinstance(value, dict)}


def _arm_control(context) -> list:
    config = Path(get_package_share_directory('solvent')) / 'config'
    slow = parse_slow_sim(LaunchConfiguration('slow_sim').perform(context))
    limits = {**scaled_parameters(config / 'amr_control.yaml', SLOW_MOTION, slow),
              **scaled_parameters(config / 'arm_control.yaml', SLOW_CLEAN, slow)}
    return [Node(
        package='solvent', executable='arm_control', name='arm_control_node', output='screen',
        parameters=[_parameters('amr_control.yaml', 'amr_control_node'),
                    _parameters('leak_inspect.yaml', 'leak_inspect'),
                    _parameters('clean_area.yaml', 'clean_area'),
                    _parameters('arm_control.yaml', 'arm_control_node'),
                    *([limits] if limits else []),
                    {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                    value_type=bool),
                     'clean_backend': LaunchConfiguration('clean'),
                     'guard_valve_path': ParameterValue(LaunchConfiguration('guard_valve_path'),
                                                        value_type=bool),
                     'valve_approach': LaunchConfiguration('valve_approach')}])]


def generate_launch_description() -> LaunchDescription:
    """arm_control 노드를 띄운다."""
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('valve_approach', default_value='side', choices=['side', 'front'],
                              description='아래 밸브를 잠그는 자리: side 오른쪽 옆, front 정면'),
        DeclareLaunchArgument('guard_valve_path', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('clean', default_value='sweep', choices=['sweep', 'physical'],
                              description='청소 방식'),
        DeclareLaunchArgument('slow_sim', default_value='1.0',
                              description='시뮬레이션이 실제보다 몇 배 느린지. 실제 시간 제한에 곱한다 (1 이상)'),
        OpaqueFunction(function=_arm_control),
    ])
