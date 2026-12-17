"""Warehouse v2 isolated SLAM or Nav2; no task manager or automatic goals."""
import math
from pathlib import Path
import struct

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

SHARE = Path(get_package_share_directory('solvent'))
SOURCE_REPO = Path(__file__).resolve().parents[3]


def _map_file(repo: Path, profile: dict) -> Path:
    """Check the saved PNG map's metadata and coverage, not localization accuracy."""
    path = repo / profile['map_file']
    if not path.is_file():
        raise RuntimeError(f'New warehouse map missing: {path}. Run mapping and save first.')
    spec = yaml.safe_load(path.read_text(encoding='utf-8'))
    resolution = float(spec['resolution'])
    x, y, yaw = map(float, spec['origin'])
    if (not all(math.isfinite(v) for v in (resolution, x, y, yaw))
            or not math.isclose(resolution, profile['map_resolution_m'], abs_tol=1e-6)
            or abs(yaw) > 1e-6):
        raise RuntimeError('Expected a 0.05 m, axis-aligned World/map occupancy map')
    image = path.parent / spec['image']
    with image.open('rb') as stream:
        header = stream.read(24)
    if len(header) != 24 or header[:8] != b'\x89PNG\r\n\x1a\n' or header[12:16] != b'IHDR':
        raise RuntimeError('Save the new occupancy map as PNG')
    width, height = struct.unpack('>II', header[16:24])
    length, breadth = profile['warehouse_size_m']
    if (width == 0 or height == 0 or x > resolution or y > resolution
            or x + width * resolution < length - resolution
            or y + height * resolution < breadth - resolution):
        raise RuntimeError('Saved map does not cover the new 14 x 9 m warehouse')
    return path


def _include(package: str, filename: str, arguments: dict) -> IncludeLaunchDescription:
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def _actions(context) -> list:
    def value(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    repo = Path(value('repo_dir')).expanduser().resolve()
    config = SHARE / 'config'
    profile = yaml.safe_load((config / 'warehouse_v2_navigation.yaml').read_text(encoding='utf-8'))
    mode = value('mode')
    rviz_file = repo / 'rviz/ridgeback_navigation.rviz'
    if not (repo / profile['scene']).is_file():
        raise RuntimeError('Warehouse v2 scene missing; check repo_dir')
    if value('rviz') == 'true' and not rviz_file.is_file():
        raise RuntimeError(f'RViz config missing: {rviz_file}')
    if mode == 'navigation':
        if value('map_aligned') != 'true':
            raise RuntimeError('Confirm measured World/map alignment before navigation')
        map_path = _map_file(repo, profile)

    sim = {'use_sim_time': True}
    actions = [
        LogInfo(msg=f'Warehouse v2 {mode}: open {profile["scene"]} in Isaac. '
                    f'World start candidate: {profile["start_pose_world"]}'),
        Node(package='solvent', executable='ridgeback_scan_adapter',
             parameters=[sim], output='screen'),
        Node(package='solvent', executable='ridgeback_drive',
             parameters=[str(config / 'ridgeback_drive.yaml'), sim], output='screen'),
    ]
    if mode == 'mapping':
        actions.append(_include('slam_toolbox', 'online_async_launch.py', {
            'use_sim_time': 'true', 'slam_params_file': str(config / 'slam_toolbox.yaml')}))
    else:
        actions.append(_include('nav2_bringup', 'bringup_launch.py', {
            'map': str(map_path), 'params_file': str(config / 'ridgeback_nav2.yaml'),
            'use_sim_time': 'true', 'autostart': 'true', 'slam': 'False'}))
        actions.append(LogInfo(msg='Set measured initial pose in RViz; no goal is sent.'))
    if value('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(rviz_file)], parameters=[sim], output='screen'))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Select one map/TF owner, mapping or navigation, without changing original launch."""
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping',
                              choices=['mapping', 'navigation']),
        DeclareLaunchArgument('repo_dir', default_value=str(SOURCE_REPO)),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('map_aligned', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=_actions),
    ])
