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
  clean        sweep | physical. physical 은 Isaac 에서 도구를 실제로 집어 닦는다
               (robot:=real 이고 Isaac 에서 leak_clean_bridge.py 를 켠 상태여야 한다)
  facility     mock | none. 시설(작업장·탱크)·지게차 상태를 mock_world 가 흉내 낸다. Isaac 시설 브리지를 쓰면 none
  forklift     none | isaac. isaac 이면 task_manager 일반 모드로 N_1~N_3 을 돈다 (S_1~S_3 은 이미 채운 것으로 본다):
               팀 지게차(forklift_full_cycle.py)가 작업장으로 옮기고 → 마스터 로봇이 위 밸브 열기 → 주입(가짜 20 s)
               → 위 밸브 잠그기 → 복귀 → 지게차가 제자리로. 누출이 나면 멈췄다가 복구 승인 뒤 이어 간다.
               facility 는 none 으로 보고 isaac_bridge 와 fill_valve_coordinator 를 켠다 (robot:=real 만)
  sequence     normal | demo. demo 면 매니저가 배정하지 않고 demo_sequence 가 N_1 → A, N_2 → B 를 정한 순서로 돌린다
               (지게차가 선 것을 확인해야 마스터가 통로로 나간다). 시작은 똑같이 /task_manager/start 로 받는다
  home_x / home_y / home_yaw   forklift:=isaac 일 때 대응을 끝낸 로봇이 돌아갈 자리 (map, m, rad)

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
from solvent.common.constants import ISAAC_FACILITY_OPERATION_ACTION
from solvent.common.slow_sim import parse_slow_sim, scaled_parameters
from solvent.task_manager.ros_names import FACILITY_OPERATION_ACTION, TASK_START_SERVICE

SHARE = Path(get_package_share_directory('solvent'))
# 로봇이 실제로 이동·확인·청소하므로 task_manager.yaml 의 기본 대기 시간보다 길게 (s)
PHASE_TIMEOUTS = {'inspect_source_timeout_sec': 600.0, 'tool_ready_timeout_sec': 400.0,
                  'cleaning_timeout_sec': 400.0}
# 도구를 집고 돌려놓는 시간까지. 안쪽(arm_control.yaml physical_clean_timeout_sec)부터 차례로 길어야 한다
PHYSICAL_CLEAN_TIMEOUT = {'clean_timeout_sec': 1600.0}
PHYSICAL_PHASE_TIMEOUT = {'cleaning_timeout_sec': 1700.0}
# goal_timeout_sec 는 실제 시간이라 시뮬레이션이 느리면(실시간의 13%) 기본 120초로는 주입이 끝나기 전에 실패한다
MOCK_WORLD = {'auto_respond': False, 'goal_timeout_sec': 1800.0}
# 실제 시간으로 재는 제한. slow_sim:=N 이면 N 배로 늘린다
SLOW_RESPONSE = ('arm_timeout_sec', 'nav_timeout_sec', 'clean_timeout_sec', 'verify_timeout_sec',
                 'valve_timeout_sec')
SLOW_NAVIGATION = ('motion_timeout_sec', 'freshness_sec', 'grid_freshness_sec', 'stop_timeout_sec',
                   'readiness_timeout_sec', 'clock_stall_sec')
SLOW_STATUS = ('sensor_timeout_sec', 'joint_window_sec')
# 누출은 그 탱크 중심에서 1.7 m (탱크 앞면 1.2 m), 옆 탱크에서는 2.4 m. 옆 탱크의 밸브를 잘못 잠그지 않게 그 사이 값
VALVE_TARGET_DISTANCE_M = 2.0   # 누출 중심 ↔ 탱크 가운데. 새 누출은 탱크 앞면 1.2 m(가운데에서 1.7 m), 옆 탱크는 2.4 m
# forklift:=isaac. Isaac 쪽 forklift_full_cycle.RUN_ID 와 같아야 한다 (명령의 run_id 를 맞춰 본다)
FULL_CYCLE_RUN_ID = 'full-cycle'
# isaac_bridge 의 지게차 단계 결과 기한 (실제 s). 느린 시뮬레이션에서 주행 한 구간이 기본 120 s 를 넘는다
FORKLIFT_GOAL_TIMEOUT_SEC = 600.0
# Isaac ↔ isaac_bridge 끊김 판정 (실제 s). 기본 1 s 는 느린 시뮬레이션에서 지게차가 출발할 때 끊겨 단계가 취소됐다 (2026-12-17).
# Isaac 쪽 forklift_full_cycle.LINK_TIMEOUT_SEC 과 같게 둔다. 그만큼 끊긴 뒤 지게차가 늦게 선다
FULL_CYCLE_LINK_TIMEOUT_SEC = 5.0
# forklift:=isaac 의 매니저 기한 (시뮬레이션 s). FILL 한 건에 위 밸브 열기·잠그기·복귀가 들어가 기본값(시설 180, 작업 300)보다 길다
FULL_CYCLE_MANAGER_TIMEOUTS = {'facility_result_timeout_sec': 2400.0, 'command_timeout_sec': 3600.0,
                               'forklift_result_timeout_sec': 600.0,
                               # Isaac 이 재생 뒤 지게차를 붙이기 전에 매니저가 켜져 '관측 단절' HOLD 가 났다 (2026-12-17)
                               'startup_grace_sec': 300.0}
# fill_valve_coordinator 의 실제 시간 제한. slow_sim 배율을 곱한다
FILL_VALVE_TIMEOUTS = ('valve_timeout_sec', 'fill_timeout_sec', 'home_timeout_sec', 'lift_clear_timeout_sec')
# sequence:=demo. 시작 요청(화면 '작업 시작', start_all.py)은 demo_sequence 가 받고, 매니저의 자체 배정 시작은 이 이름으로 돌린다.
# 둘 다 시작되면 같은 지게차에 명령이 이중으로 간다
NORMAL_START_SERVICE = '/task_manager/start_normal'
DEMO_START_SERVICE = '/demo_sequence/start'
DEMO_OBSERVATION_MAX_AGE_SEC = 5.0      # 시연 매니저 관측 허용 시간 (s, 기본 task_manager.yaml 2.0)
UNUSED = '/mock_world/unused'
MOCK_WORLD_REMAPS = [(name, UNUSED + name) for name in (
    '/master/status', '/amr_control/close_valve', '/task_manager/leak_report', '/leak_event')]


def _config(name: str) -> str:
    return str(SHARE / 'config' / name)


def _include(name: str, **arguments: str) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(SHARE / 'launch' / name)),
        launch_arguments={'use_sim_time': 'true', **arguments}.items())


def _nodes(context) -> list:
    robot = LaunchConfiguration('robot').perform(context)
    facility = LaunchConfiguration('facility').perform(context)
    if robot not in ('mock', 'real') or facility not in ('mock', 'none'):
        raise RuntimeError(f'robot 은 mock|real, facility 는 mock|none: {robot}, {facility}')
    forklift = LaunchConfiguration('forklift').perform(context)
    if forklift not in ('none', 'isaac') or (forklift == 'isaac' and robot != 'real'):
        raise RuntimeError(f'forklift 는 none|isaac 이고 isaac 은 robot:=real 에서만 됩니다: {forklift}')
    sequence = LaunchConfiguration('sequence').perform(context)
    if sequence not in ('normal', 'demo') or (sequence == 'demo' and forklift != 'isaac'):
        raise RuntimeError(f'sequence 는 normal|demo 이고 demo 는 forklift:=isaac 에서만 됩니다: {sequence}')
    demo = sequence == 'demo'
    if forklift == 'isaac':
        facility = 'none'          # 시설·지게차 상태는 Isaac 이 보낸다
    clean = LaunchConfiguration('clean').perform(context)
    physical = clean == 'physical'
    if physical and robot != 'real':
        raise RuntimeError('clean:=physical 은 robot:=real 에서만 됩니다')
    sim_time = {'use_sim_time': robot == 'real'}
    slow = parse_slow_sim(LaunchConfiguration('slow_sim').perform(context))

    def scaled(file_name: str, names: tuple) -> dict:
        return scaled_parameters(SHARE / 'config' / file_name, names, slow)

    def node(executable: str, name: str, parameters: list, **options) -> Node:
        return Node(package='solvent', executable=executable, name=name, output='screen',
                    parameters=[*parameters, sim_time], **options)

    phases = {**PHASE_TIMEOUTS, **(PHYSICAL_PHASE_TIMEOUT if physical else {})}
    manager = {'default_leak_cause': LaunchConfiguration('leak_cause').perform(context),
               'allow_empty_valve_target': True,
               'valve_target_max_distance_m': VALVE_TARGET_DISTANCE_M,
               **{name: seconds * slow for name, seconds in phases.items()}}
    limits = scaled('leak_response.yaml', SLOW_RESPONSE)
    if physical:
        limits.update({name: seconds * slow for name, seconds in PHYSICAL_CLEAN_TIMEOUT.items()})
    # 로봇 상태는 시뮬레이션 시간 주기로 나가므로 거꾸로 자주 보내야 매니저가 끊김으로 보지 않는다
    status = scaled('master_status.yaml', SLOW_STATUS)
    for name, value in scaled('master_status.yaml', ('publish_period_sec',)).items():
        status[name] = value / slow ** 2
    response = [_config('leak_response.yaml'), *([limits] if limits else []),
                {'grid_clean_enabled': physical}]
    if forklift == 'isaac':
        manager.update({'frame_id': 'map', 'run_id': FULL_CYCLE_RUN_ID,
                        **{name: seconds * slow for name, seconds in FULL_CYCLE_MANAGER_TIMEOUTS.items()}})
        home = {f'home_{name}_{unit}': float(LaunchConfiguration(f'home_{name}').perform(context))
                for name, unit in (('x', 'm'), ('y', 'm'), ('yaw', 'rad'))}
        response.append({'home_return_enabled': True, **home})
    if demo:
        # Isaac 이 잠깐(2초 넘게) 멈춰도 관측 단절 HOLD 가 나지 않게 시연에서만 늘린다 (task_manager.yaml 은 그대로)
        manager['observation_max_age_sec'] = DEMO_OBSERVATION_MAX_AGE_SEC
    nodes = [
        node('task_manager', 'task_manager', [_config('task_manager.yaml'), manager],
             remappings=[(TASK_START_SERVICE, NORMAL_START_SERVICE)] if demo else []),
        node('leak_response', 'leak_response', response),
        node('leak_scenario', 'leak_scenario', [_config('leak_scenario.yaml')]),
    ]
    if forklift == 'isaac':
        nodes += [
            # task_manager 의 /facility/operation 은 fill_valve_coordinator 가 받고 시설 동작만 isaac_bridge 로 넘긴다
            node('isaac_bridge', 'isaac_bridge', [{'goal_timeout_sec': FORKLIFT_GOAL_TIMEOUT_SEC * slow,
                                                   'link_timeout_sec': FULL_CYCLE_LINK_TIMEOUT_SEC}],
                 remappings=[(FACILITY_OPERATION_ACTION, ISAAC_FACILITY_OPERATION_ACTION)]),
            node('fill_valve_coordinator', 'fill_valve_coordinator',
                 [_config('fill_valve_coordinator.yaml'), scaled('fill_valve_coordinator.yaml', FILL_VALVE_TIMEOUTS),
                  home]),
        ]
    if demo:
        nodes.append(node('demo_sequence', 'demo_sequence', [
            _config('demo_sequence.yaml'), _config('demo_sequence_isaac.yaml'),
            {'master_home_xy_m': [home['home_x_m'], home['home_y_m']],
             'master_home_yaw_rad': home['home_yaw_rad']}],
            remappings=[(DEMO_START_SERVICE, TASK_START_SERVICE)]))
    if facility == 'mock':
        nodes.append(node('mock_world', 'mock_world', [MOCK_WORLD],
                          remappings=MOCK_WORLD_REMAPS))
    if robot == 'mock':
        return [*nodes, node('mock_master', 'mock_master', [])]
    approach = scaled('spill_navigation.yaml', SLOW_NAVIGATION)
    return [
        *nodes,
        node('master_status', 'master_status',
             [_config('master_status.yaml'), *([status] if status else [])]),
        # 한 프로세스에 노드가 둘이라 이름을 주지 않는다 (주면 둘 다 같은 이름이 된다)
        Node(package='solvent', executable='spill_approach', output='screen',
             parameters=[_config('spill_navigation.yaml'), _config('spill_approach.yaml'),
                         sim_time, *([approach] if approach else [])]),
        _include('arm_control.launch.py', clean=clean, slow_sim=str(slow)),
        _include('vision.launch.py', slow_sim=str(slow), mask_lift=str(forklift == 'isaac').lower()),
    ]


def generate_launch_description() -> LaunchDescription:
    """인자를 읽어 필요한 노드를 띄운다."""
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='mock', description='mock | real'),
        DeclareLaunchArgument('facility', default_value='mock', description='mock | none'),
        DeclareLaunchArgument('clean', default_value='sweep', choices=['sweep', 'physical'],
                              description='청소 방식'),
        DeclareLaunchArgument('leak_cause', default_value='UNKNOWN',
                              description='UNKNOWN | IBC_VALVE | SUPPLY_LINE | TRANSPORT'),
        DeclareLaunchArgument('slow_sim', default_value='1.0',
                              description='시뮬레이션이 실제보다 몇 배 느린지. 실제 시간 제한에 곱한다 (1 이상)'),
        DeclareLaunchArgument('forklift', default_value='none', description='none | isaac'),
        DeclareLaunchArgument('sequence', default_value='normal',
                              description='normal | demo (demo_sequence 가 지게차·마스터 순서를 정한다)'),
        DeclareLaunchArgument('home_x', default_value='1.0', description='복귀 x (map, m)'),
        DeclareLaunchArgument('home_y', default_value='6.0', description='복귀 y (map, m)'),
        DeclareLaunchArgument('home_yaw', default_value='0.0', description='복귀 방향 (map, rad)'),
        OpaqueFunction(function=_nodes),
    ])
