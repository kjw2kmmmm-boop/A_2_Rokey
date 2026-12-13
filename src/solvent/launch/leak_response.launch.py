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
  clean        tool | suction. tool(기본) = arm_control 청소기 방식, suction = suction_clean 수직 흡입 (1차 통합)
               suction 이면 arm_control 청소 서버를 끄고 leak_response_suction.yaml(청소 거리),
               leak_scenario_suction.yaml(시험 누출 지름 0.24 m)을 덧씌운다
  verify       wrist | stub. wrist(기본) = 손목 카메라 확인, stub = 1차 통합 대역 (suction 과 같이만 쓴다)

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
import yaml

SHARE = Path(get_package_share_directory('solvent'))
# 로봇이 실제로 이동·확인·청소하므로 task_manager.yaml 의 기본 대기 시간보다 길게 (s)
PHASE_TIMEOUTS = {'inspect_source_timeout_sec': 600.0, 'tool_ready_timeout_sec': 400.0,
                  'cleaning_timeout_sec': 400.0}
UNUSED = '/mock_world/unused'
MOCK_WORLD_REMAPS = [(name, UNUSED + name) for name in (
    '/master/status', '/amr_control/close_valve', '/task_manager/leak_report', '/leak_event')]


def _config(name: str) -> str:
    return str(SHARE / 'config' / name)


def _include(name: str, arguments: dict = None) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / 'launch' / name)),
        launch_arguments={'use_sim_time': 'true', **(arguments or {})}.items())


def _parameters(file_name: str, node_name: str) -> dict:
    data = yaml.safe_load((SHARE / 'config' / file_name).read_text(encoding='utf-8'))
    return {key: value for key, value in data[node_name]['ros__parameters'].items()
            if not isinstance(value, dict)}


def _nodes(context) -> list:
    robot = LaunchConfiguration('robot').perform(context)
    facility = LaunchConfiguration('facility').perform(context)
    clean = LaunchConfiguration('clean').perform(context)
    verify = LaunchConfiguration('verify').perform(context)
    if robot not in ('mock', 'real') or facility not in ('mock', 'none'):
        raise RuntimeError(f'robot 은 mock|real, facility 는 mock|none: {robot}, {facility}')
    if clean not in ('tool', 'suction') or verify not in ('wrist', 'stub'):
        raise RuntimeError(f'clean 은 tool|suction, verify 는 wrist|stub: {clean}, {verify}')
    if verify == 'stub' and clean != 'suction':
        raise RuntimeError('verify:=stub 은 clean:=suction 과 같이만 쓴다 (대역은 흡입 노드 안에 있다)')
    suction = robot == 'real' and clean == 'suction'
    sim_time = {'use_sim_time': robot == 'real'}

    def node(executable: str, name: str, parameters: list, **options) -> Node:
        return Node(package='solvent', executable=executable, name=name, output='screen',
                    parameters=[*parameters, sim_time], **options)

    manager = {'default_leak_cause': LaunchConfiguration('leak_cause').perform(context),
               **PHASE_TIMEOUTS}
    nodes = [
        node('task_manager', 'task_manager', [_config('task_manager.yaml'), manager]),
        node('leak_response', 'leak_response',
             [_config('leak_response.yaml'),
              *([_config('leak_response_suction.yaml')] if suction else [])]),
        node('leak_scenario', 'leak_scenario',
             [_config('leak_scenario.yaml'),
              *([_config('leak_scenario_suction.yaml')] if suction else [])]),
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
        _include('arm_control.launch.py', {'clean_server': 'false' if suction else 'true'}),
        *([_include('vision.launch.py')] if verify == 'wrist' else []),
        *([_suction_node(verify == 'stub', sim_time)] if suction else []),
    ]


def _suction_node(verify_stub: bool, sim_time: dict) -> Node:
    """수직 흡입 노드. 부모(amr_control)의 밸브 액션은 arm_control 과 겹치므로 안 쓰는 이름으로 돌린다."""
    margin = _parameters('leak_response.yaml', 'leak_response')['verify_margin_m']
    return Node(package='solvent', executable='suction_clean', name='suction_clean_node',
                output='screen',
                parameters=[_parameters('amr_control.yaml', 'amr_control_node'),
                            _parameters('suction_arm.yaml', 'suction_arm'),
                            {'verify_stub_enabled': verify_stub, 'verify_margin_m': margin},
                            sim_time],
                remappings=[('/amr_control/close_valve', '/suction_clean/unused_close_valve')])


def generate_launch_description() -> LaunchDescription:
    """인자를 읽어 필요한 노드를 띄운다."""
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='mock', description='mock | real'),
        DeclareLaunchArgument('facility', default_value='mock', description='mock | none'),
        DeclareLaunchArgument('leak_cause', default_value='UNKNOWN',
                              description='UNKNOWN | IBC_VALVE | SUPPLY_LINE | TRANSPORT'),
        DeclareLaunchArgument('clean', default_value='tool', description='tool | suction'),
        DeclareLaunchArgument('verify', default_value='wrist', description='wrist | stub'),
        OpaqueFunction(function=_nodes),
    ])
