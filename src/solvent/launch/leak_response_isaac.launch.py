"""
Isaac 로봇으로 누출 대응을 돌릴 때 노트북에서 켤 것을 한 번에 켠다. Isaac 쪽은 먼저 켜 둔다.

    ros2 launch solvent leak_response_isaac.launch.py

켜는 것: scan adapter, drive, Nav2(지도 + 시작 위치), RViz, leak_response(robot:=real),
rosbridge(9090), web_video_server(8080), 프론트엔드(http://localhost:8000/#control)

이 launch 는 주행 명령을 보내지 않는다. 화면에서 작업을 시작하기 전에 RViz 에서 라이다 점이 지도와 겹치는지 확인한다.

인자
  initial_x / initial_y / initial_yaw   로봇이 지금 있는 map 위치 (m, rad). 기본은 씬의 시작 위치.
                                        로봇이 움직인 뒤 다시 켤 때는 지금 위치를 넣거나 RViz 2D Pose Estimate 로 고친다
  repo_dir   maps/, rviz/, frontend/ 가 있는 저장소 폴더. 기본은 이 파일이 있는 저장소 (--symlink-install 빌드)
  rviz       true | false
  facility, leak_cause, clean, verify   leak_response.launch.py 로 그대로 넘긴다

1차 통합 (수직 흡입 + 확인 대역):
    ros2 launch solvent leak_response_isaac.launch.py clean:=suction verify:=stub
"""
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

SHARE = Path(get_package_share_directory('solvent'))
SOURCE_REPO = Path(__file__).resolve().parents[3]
MAP_FILE = 'maps/solvent_facility/solvent_facility_v2.yaml'
RVIZ_FILE = 'rviz/ridgeback_navigation.rviz'
FRONTEND_SERVER = 'frontend/tools/serve.py'


def _nav2_params_with_start_pose(x: float, y: float, yaw: float) -> str:
    """Nav2 설정에 시작 위치만 더한 임시 파일을 만든다 (원본 yaml 은 네비 담당 파일이라 고치지 않는다)."""
    source = SHARE / 'config' / 'ridgeback_nav2_spill_test.yaml'
    params = yaml.safe_load(source.read_text(encoding='utf-8'))
    params['amcl']['ros__parameters'].update(
        set_initial_pose=True, initial_pose={'x': x, 'y': y, 'z': 0.0, 'yaw': yaw})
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
    nav2_params = _nav2_params_with_start_pose(
        *(float(value(name)) for name in ('initial_x', 'initial_y', 'initial_yaw')))
    sim_time = {'use_sim_time': True}
    actions = [
        Node(package='solvent', executable='ridgeback_scan_adapter', output='screen',
             parameters=[sim_time]),
        Node(package='solvent', executable='ridgeback_drive', output='screen',
             parameters=[str(SHARE / 'config' / 'ridgeback_drive.yaml'), sim_time]),
        # slam 은 Nav2 가 파이썬 식으로 읽어 대문자 False 여야 한다
        _include('nav2_bringup', 'bringup_launch.py', {
            'map': str(repo / MAP_FILE), 'params_file': nav2_params,
            'use_sim_time': 'true', 'autostart': 'true', 'slam': 'False'}),
        _include('solvent', 'leak_response.launch.py', {
            'robot': 'real', 'facility': value('facility'), 'leak_cause': value('leak_cause'),
            'clean': value('clean'), 'verify': value('verify')}),
        _include('rosbridge_server', 'rosbridge_websocket_launch.xml', {}),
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
        DeclareLaunchArgument('repo_dir', default_value=str(SOURCE_REPO), description='저장소 폴더'),
        DeclareLaunchArgument('rviz', default_value='true', description='true | false'),
        DeclareLaunchArgument('facility', default_value='mock', description='mock | none'),
        DeclareLaunchArgument('leak_cause', default_value='UNKNOWN',
                              description='UNKNOWN | IBC_VALVE | SUPPLY_LINE | TRANSPORT'),
        DeclareLaunchArgument('clean', default_value='tool', description='tool | suction'),
        DeclareLaunchArgument('verify', default_value='wrist', description='wrist | stub'),
        OpaqueFunction(function=_actions),
    ])
