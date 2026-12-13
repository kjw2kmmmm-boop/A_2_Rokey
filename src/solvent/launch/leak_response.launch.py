"""
누출 대응 전체 실행: 매니저 + 누출 대응 + 네비·팔·비전 연결 + 누출 시험.

    ros2 launch solvent leak_response.launch.py                # 가짜 로봇 (Isaac 없이 흐름·화면 시험)
    # Isaac 로봇. Nav2·drive·scan adapter 는 따로 켠다
    ros2 launch solvent leak_response.launch.py robot:=real

화면: ros2 launch rosbridge_server rosbridge_websocket_launch.xml + frontend (작업 제어 탭 → 누출 시험)

인자
  robot        mock | real
  leak_cause   누출 원인. UNKNOWN(기본)은 밸브 잠금을 건너뛴다. IBC_VALVE 면 먼저 탱크 밸브를 잠그러 가는데,
               밸브 앞 정지점이 시험용 누출 자리와 겹쳐 누출을 밟을 수 있다 (누출 위치를 옮긴 뒤 쓴다)
  facility     mock | none. 시설(작업장·탱크)·지게차 상태를 mock_world 가 흉내 낸다. Isaac 시설 브리지를 쓰면 none

시설 없이는 매니저가 시작하지 못해 기본으로 mock_world 를 같이 켠다. mock_world 가 마스터 로봇까지 흉내 내지 않도록
마스터 관련 이름은 안 쓰는 이름으로 돌린다.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = Path(get_package_share_directory('solvent'))
# 로봇이 실제로 이동·확인·청소하므로 task_manager.yaml 의 기본 대기 시간보다 길게 (s)
PHASE_TIMEOUTS = {'inspect_source_timeout_sec': 600.0, 'tool_ready_timeout_sec': 400.0,
                  'cleaning_timeout_sec': 400.0}
UNUSED = '/mock_world/unused'
MOCK_WORLD_REMAPS = [(name, UNUSED + name) for name in (
    '/master/status', '/amr_control/close_valve', '/task_manager/leak_report', '/leak_event')]


def _config(name: str) -> str:
    return str(SHARE / 'config' / name)


def _include(name: str) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / 'launch' / name)),
        launch_arguments={'use_sim_time': 'true'}.items())


def _nodes(context) -> list:
    robot = LaunchConfiguration('robot').perform(context)
    facility = LaunchConfiguration('facility').perform(context)
    if robot not in ('mock', 'real') or facility not in ('mock', 'none'):
        raise RuntimeError(f'robot 은 mock|real, facility 는 mock|none: {robot}, {facility}')
    sim_time = {'use_sim_time': robot == 'real'}

    def node(executable: str, name: str, parameters: list, **options) -> Node:
        return Node(package='solvent', executable=executable, name=name, output='screen',
                    parameters=[*parameters, sim_time], **options)

    manager = {'default_leak_cause': LaunchConfiguration('leak_cause').perform(context),
               **PHASE_TIMEOUTS}
    nodes = [
        node('task_manager', 'task_manager', [_config('task_manager.yaml'), manager]),
        node('leak_response', 'leak_response', [_config('leak_response.yaml')]),
        node('leak_scenario', 'leak_scenario', [_config('leak_scenario.yaml')]),
    ]
    if facility == 'mock':
        nodes.append(node('mock_world', 'mock_world', [{'auto_respond': False}],
                          remappings=MOCK_WORLD_REMAPS))
    if robot == 'mock':
        return [*nodes, node('mock_master', 'mock_master', [])]
    return [
        *nodes,
        node('master_status', 'master_status', [_config('master_status.yaml')]),
        # 한 프로세스에 노드가 둘이라 이름을 주지 않는다 (주면 둘 다 같은 이름이 된다)
        Node(package='solvent', executable='spill_approach', output='screen',
             parameters=[_config('spill_navigation.yaml'), _config('spill_approach.yaml'),
                         sim_time]),
        _include('arm_control.launch.py'),
        _include('vision.launch.py'),
    ]


def generate_launch_description() -> LaunchDescription:
    """인자를 읽어 필요한 노드를 띄운다."""
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='mock', description='mock | real'),
        DeclareLaunchArgument('facility', default_value='mock', description='mock | none'),
        DeclareLaunchArgument('leak_cause', default_value='UNKNOWN',
                              description='UNKNOWN | IBC_VALVE | SUPPLY_LINE | TRANSPORT'),
        OpaqueFunction(function=_nodes),
    ])
