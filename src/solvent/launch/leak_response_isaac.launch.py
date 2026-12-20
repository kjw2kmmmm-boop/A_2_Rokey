"""
Isaac 로봇으로 누출 대응을 돌릴 때 노트북에서 켤 것을 한 번에 켠다. Isaac 쪽은 먼저 켜 둔다.

    ros2 launch solvent leak_response_isaac.launch.py

켜는 것: scan adapter, drive, Nav2(지도 + 시작 위치), RViz, leak_response(robot:=real),
rosbridge(9090), web_video_server(8080), 프론트엔드(http://localhost:8000/#control)

이 launch 는 주행 명령을 보내지 않는다. 화면에서 작업을 시작하기 전에 RViz 에서 라이다 점이 지도와 겹치는지 확인한다.

인자
  initial_x / initial_y / initial_yaw   Isaac 을 재생할 때 로봇이 있던 map 위치 (m, rad). 기본은 씬의 시작 위치.
                                        지금 위치는 여기에 /odom (재생 뒤 움직인 만큼) 을 더해 구한다.
                                        /odom 이 안 오면 켜지 않는다 (틀린 위치로 주행하지 않게)
  odom_timeout_sec   /odom 을 기다리는 시간
  repo_dir   maps/, rviz/, frontend/ 가 있는 저장소 폴더. 기본은 이 파일이 있는 저장소 (--symlink-install 빌드)
  rviz       true | false
  clean      physical(기본) 은 도구를 실제로 집어 닦는다. sweep 은 닦는 동작만 한다
  facility, leak_cause   leak_response.launch.py 로 그대로 넘긴다
  forklift   none | isaac. isaac 이면 팀 지게차가 N_1 → A 를 옮기는 중에 누출 대응을 한다 (leak_response.launch.py).
             대응이 끝난 로봇은 initial_x/y/yaw 로 돌아간다. Isaac 쪽은 start_all.py --forklift 로 켠다
"""
import math
import os
from pathlib import Path
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from solvent.common.geometry import normalize_angle, quaternion_to_yaw, rotate_2d
from solvent.common.slow_sim import parse_slow_sim, scaled_parameters
import yaml

SHARE = Path(get_package_share_directory('solvent'))
SOURCE_REPO = Path(__file__).resolve().parents[3]
MAP_FILE = 'maps/solvent_facility/solvent_facility_v2.yaml'
RVIZ_FILE = 'rviz/ridgeback_navigation.rviz'
FRONTEND_SERVER = 'frontend/tools/serve.py'
ODOM_TOPIC = '/odom'
# Nav2 원본 값 20 ms 는 노트북이 잠깐 밀리기만 해도 넘어가, 도착 직전 이동을 실패로 끝냈다 (2026-12-14 Isaac)
NAV_SERVER_TIMEOUT_MS = 1000
FORKLIFT_CLOUD_TOPIC = '/forklift_obstacle_cloud'   # nav/forklift_obstacle_node.CLOUD_TOPIC
NAV_SPEED_MPS = 0.3                                # 원래 값 (0.45 로 올린 뒤 팔 복귀 실패, 2026-12-18 사용자 요청으로 되돌림)
SLOW_DRIVE = ('cmd_timeout', 'odom_timeout')      # slow_sim:=N 이면 N 배로 늘린다 (이름에 단위가 없지만 초)


def _pose_now(start: tuple, timeout_sec: float) -> tuple:
    """재생할 때 위치 start (x, y, yaw) 에 /odom 을 더한 지금 map 위치. 안 오면 RuntimeError."""
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('leak_response_start_pose', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    received = []
    node.create_subscription(Odometry, ODOM_TOPIC, received.append, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout_sec
    try:
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
    if not received:
        raise RuntimeError(f'{ODOM_TOPIC} 이 {timeout_sec:.0f}초 동안 오지 않아 로봇 위치를 모릅니다. '
                           'Isaac 이 재생 중인지, ROS_DOMAIN_ID 가 같은지 확인하세요')
    pose = received[-1].pose.pose
    turn = pose.orientation
    dx, dy = rotate_2d(pose.position.x, pose.position.y, start[2])
    yaw = normalize_angle(start[2] + quaternion_to_yaw(turn.x, turn.y, turn.z, turn.w))
    return start[0] + dx, start[1] + dy, yaw


def _add_forklift_source(params: dict) -> None:
    """
    두 costmap 장애물 층에 지게차 가상 장애물 점구름을 marking 전용 소스로 더한다.

    라이다가 낮은 포크·지게차 뒤쪽을 못 봐 부딪혔다 (2026-12-18). 지나온 자리는 노드가 costmap 비우기로 지운다.
    """
    source = {'topic': FORKLIFT_CLOUD_TOPIC, 'data_type': 'PointCloud2', 'marking': True,
              'clearing': False, 'min_obstacle_height': 0.0, 'max_obstacle_height': 2.0,
              # 점구름 원점은 map 원점이라 창고 어디든 닿게 넉넉히 둔다
              'obstacle_max_range': 30.0, 'obstacle_min_range': 0.0}
    for costmap in ('local_costmap', 'global_costmap'):
        layer = params[costmap][costmap]['ros__parameters']['obstacle_layer']
        sources = layer['observation_sources'].split()
        if 'forklift' not in sources:
            layer['observation_sources'] = ' '.join(sources + ['forklift'])
        layer['forklift'] = dict(source)


def _nav2_params_with_start_pose(x: float, y: float, yaw: float,
                                 forklift_obstacle: bool = False) -> str:
    """Nav2 설정에 시작 위치와 응답 제한을 넣은 임시 파일 (원본 yaml 은 네비 담당 파일이라 고치지 않는다)."""
    source = SHARE / 'config' / 'ridgeback_nav2_spill_test.yaml'
    params = yaml.safe_load(source.read_text(encoding='utf-8'))
    params['amcl']['ros__parameters'].update(
        set_initial_pose=True, initial_pose={'x': x, 'y': y, 'z': 0.0, 'yaw': yaw})
    params['bt_navigator']['ros__parameters']['default_server_timeout'] = NAV_SERVER_TIMEOUT_MS
    params['controller_server']['ros__parameters']['FollowPath'].update(
        min_vel_x=-NAV_SPEED_MPS, min_vel_y=-NAV_SPEED_MPS, max_vel_x=NAV_SPEED_MPS,
        max_vel_y=NAV_SPEED_MPS, max_speed_xy=NAV_SPEED_MPS)
    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'][:2] = [NAV_SPEED_MPS] * 2
    smoother['min_velocity'][:2] = [-NAV_SPEED_MPS] * 2
    if forklift_obstacle:
        _add_forklift_source(params)
    handle, path = tempfile.mkstemp(prefix='nav2_start_pose_', suffix='.yaml')
    with os.fdopen(handle, 'w', encoding='utf-8') as file:
        yaml.safe_dump(params, file)
    return path


def _include(package: str, name: str, arguments: dict) -> IncludeLaunchDescription:
    path = Path(get_package_share_directory(package)) / 'launch' / name
    return IncludeLaunchDescription(AnyLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def _actions(context) -> list:
    def value(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    repo = Path(value('repo_dir')).expanduser()
    missing = [name for name in (MAP_FILE, RVIZ_FILE, FRONTEND_SERVER)
               if not (repo / name).is_file()]
    if missing:
        raise RuntimeError(f'{repo} 에 {missing} 가 없습니다. repo_dir:=<저장소 폴더> 를 넣으세요')
    start = tuple(float(value(name)) for name in ('initial_x', 'initial_y', 'initial_yaw'))
    slow = parse_slow_sim(value('slow_sim'))
    drive = scaled_parameters(SHARE / 'config' / 'ridgeback_drive.yaml', SLOW_DRIVE, slow)
    x, y, yaw = _pose_now(start, float(value('odom_timeout_sec')))
    with_forklift = value('forklift') == 'isaac'
    nav2_params = _nav2_params_with_start_pose(x, y, yaw, forklift_obstacle=with_forklift)
    sim_time = {'use_sim_time': True}
    actions = [
        LogInfo(msg=f'로봇 지금 위치 (map): x={x:.2f} y={y:.2f} m, 방향 {math.degrees(yaw):.0f}도'),
        Node(package='solvent', executable='ridgeback_scan_adapter', output='screen',
             parameters=[sim_time]),
        Node(package='solvent', executable='ridgeback_drive', output='screen',
             parameters=[str(SHARE / 'config' / 'ridgeback_drive.yaml'), sim_time,
                         *([drive] if drive else [])]),
        # slam 은 Nav2 가 파이썬 식으로 읽어 대문자 False 여야 한다
        _include('nav2_bringup', 'bringup_launch.py', {
            'map': str(repo / MAP_FILE), 'params_file': nav2_params,
            'use_sim_time': 'true', 'autostart': 'true', 'slam': 'False'}),
        _include('solvent', 'leak_response.launch.py', {
            'robot': 'real', 'clean': value('clean'), 'facility': value('facility'),
            'leak_cause': value('leak_cause'), 'slow_sim': str(slow), 'forklift': value('forklift'),
            'sequence': value('sequence'),
            'home_x': str(start[0]), 'home_y': str(start[1]), 'home_yaw': str(start[2])}),
        _include('rosbridge_server', 'rosbridge_websocket_launch.xml', {}),
        *([Node(package='solvent', executable='forklift_obstacle', output='screen',
                parameters=[str(SHARE / 'config' / 'forklift_obstacle.yaml'), sim_time])]
          if with_forklift else []),
        Node(package='web_video_server', executable='web_video_server', output='screen'),
        ExecuteProcess(cmd=['python3', '-u', str(repo / FRONTEND_SERVER)], output='screen'),
    ]
    if value('rviz').lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(repo / RVIZ_FILE)], parameters=[sim_time]))
    return actions


def generate_launch_description() -> LaunchDescription:
    """인자를 읽어 필요한 것을 모두 띄운다."""
    return LaunchDescription([
        # 기본 시작 위치: isaac_sim/scenes/ridgeback_m0609_navigation.usda 의 /ridgeback 위치
        DeclareLaunchArgument('initial_x', default_value='1.0', description='시작 x (map, m)'),
        DeclareLaunchArgument('initial_y', default_value='6.0', description='시작 y (map, m)'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0', description='시작 방향 (map, rad)'),
        DeclareLaunchArgument('odom_timeout_sec', default_value='10.0',
                              description='/odom 을 기다리는 시간 (s)'),
        DeclareLaunchArgument('repo_dir', default_value=str(SOURCE_REPO), description='저장소 폴더'),
        DeclareLaunchArgument('rviz', default_value='true', description='true | false'),
        DeclareLaunchArgument('facility', default_value='mock', description='mock | none'),
        DeclareLaunchArgument('clean', default_value='physical', choices=['sweep', 'physical'],
                              description='청소 방식'),
        DeclareLaunchArgument('leak_cause', default_value='UNKNOWN',
                              description='UNKNOWN | IBC_VALVE | SUPPLY_LINE | TRANSPORT'),
        DeclareLaunchArgument('slow_sim', default_value='1.0',
                              description='시뮬레이션이 실제보다 몇 배 느린지. 실제 시간 제한에 곱한다 (1 이상)'),
        DeclareLaunchArgument('forklift', default_value='none', description='none | isaac'),
        DeclareLaunchArgument('sequence', default_value='normal', description='normal | demo'),
        OpaqueFunction(function=_actions),
    ])
