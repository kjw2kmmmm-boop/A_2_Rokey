"""
시연 순서 조율(demo_sequence) 목업 실행: 기존 mock 계열 + demo_sequence_node.

    ros2 launch solvent demo_sequence_mock.launch.py
    ros2 service call /demo_sequence/start std_srvs/srv/Trigger   # 시연 한 판 시작
    ros2 topic echo /demo_sequence/status

재사용하는 기존 구성 (leak_response.launch.py robot:=mock, facility:=mock)
  task_manager (일반 배정은 시작하지 않는다: /task_manager/start를 부르지 않음.
                누출 격리는 이 노드의 safety_supervisor가 맡는다)
  leak_response, leak_scenario, mock_world, mock_master
  fill_valve_coordinator는 띄우지 않는다 (forklift:=none).

mock이 채우지 못하는 인터페이스 (가짜 서버를 만들지 않고 그대로 보고한다)
  - /facility/operation_isaac (FacilityOperation): mock_world는 /facility/operation만 제공한다.
    demo_sequence의 FACILITY_OP는 실패 결과로 넘어가고 조율기가 HOLD로 간다.
  - /amr_control/open_valve (CloseValve): mock_master/mock_world 모두 close_valve만 제공한다.
  - navigate_to_pose (NavigateToPose): mock에는 Nav2가 없어 MASTER_HOME을 못 채운다
    (mock_master의 이동은 NavigateToSpill 전용이다).
  - /lift/robot_pose (PoseStamped): 발행자가 없다 (mock_world는 RobotStatus만 낸다).
    그래서 이탈(lift_clear) 조건이 열리지 않을 수 있다.
채워지는 것: /facility/station_state·tank_state, /lift/step, /lift/status·/master/status,
  /master/robot_pose, /amr_control/close_valve, /facility/cutoff_supply,
  /task_manager/safety_status·/task_manager/stop, /leak_event (mock_master 경유).

인자
  records_path  조율기 records를 append할 jsonl 경로 (빈 값이면 파일 없음)
시간 기준: mock 계열과 같이 wall time (use_sim_time:=false).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """기존 mock 실행을 포함하고 demo_sequence_node를 더한다."""
    share = get_package_share_directory('solvent')
    config = os.path.join(share, 'config', 'demo_sequence.yaml')
    records_path = ParameterValue(LaunchConfiguration('records_path'), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('records_path', default_value='',
                              description='조율기 records jsonl 경로 (빈 값이면 없음)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch',
                                                       'leak_response.launch.py')),
            launch_arguments={
                'robot': 'mock', 'facility': 'mock', 'forklift': 'none',
                'clean': 'sweep', 'leak_cause': 'UNKNOWN', 'slow_sim': '1.0',
            }.items()),
        Node(package='solvent', executable='demo_sequence', name='demo_sequence',
             output='screen',
             parameters=[config, {'use_sim_time': False, 'records_path': records_path,
                                  'nav2_lifecycle_node': ''}]),
    ])
