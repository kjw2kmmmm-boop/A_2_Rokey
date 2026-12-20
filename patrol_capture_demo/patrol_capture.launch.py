"""Isolated Isaac-only SLAM/AMCL + Nav2 and RViz presentation capture."""
import math
import sys
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, ExecuteProcess, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from configure import VIEWS, nav_params, generate_presets


def include(package,filename,arguments):
    path=Path(get_package_share_directory(package))/'launch'/filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def actions(context):
    v=lambda name: LaunchConfiguration(name).perform(context)
    repo=Path(v('repo_dir')).expanduser().resolve()
    mode=v('mode')
    four_wheel=v('four_wheel').lower()=='true'
    if four_wheel and mode!='navigation':raise ValueError('Four-wheel navigation only')
    view=v('view')
    if mode not in ('navigation','slam'):
        raise ValueError('mode must be navigation or slam')
    if view=='auto':
        view='slam' if mode=='slam' else 'patrol'
    if view not in VIEWS or (mode=='slam' and view=='amcl') or (mode=='navigation' and view=='slam'):
        raise ValueError('SLAM and AMCL capture require distinct modes')
    cfg=repo/'src/solvent/config'
    capture=HERE/'config/capture.yaml'
    settings=yaml.safe_load(capture.read_text())
    speed=float(v('speed') or settings['speed_mps'])
    initial=tuple(float(v(n)) for n in ('initial_x','initial_y','initial_yaw'))
    if not all(map(math.isfinite,initial)) or not 0.03<=speed<=0.20:
        raise ValueError('invalid initial pose or capture speed (0.03–0.20 m/s)')
    points=Path(v('points')).expanduser() if v('points') else cfg/'patrol_points.yaml'
    points=points.resolve()
    if not points.is_file():
        raise ValueError(f'No patrol points file: {points}')
    tmp=Path(tempfile.mkdtemp(prefix='rokey_patrol_capture_'))
    params=tmp/'nav2.yaml'
    base=yaml.safe_load((cfg/'ridgeback_nav2_spill_test.yaml').read_text())
    params.write_text(yaml.safe_dump(nav_params(base,initial,speed,mode,
        float(settings['marker_lifetime_sec']),four_wheel=four_wheel),sort_keys=False))
    generate_presets(repo,tmp)
    common={'params_file':str(params),'use_sim_time':'true','autostart':'true'}
    sim={'use_sim_time':True}
    out=[
        LogInfo(msg=f'Capture mode={mode}, view={view}. RViz presets: {tmp}'),
        Node(package='solvent',executable='ridgeback_scan_adapter',parameters=[sim],output='screen')]
    if not four_wheel:
        out.append(Node(package='solvent',executable='ridgeback_drive',parameters=[
            str(cfg/'ridgeback_drive.yaml'),sim,{'max_linear_speed':speed}],output='screen'))
    else:
        out.append(LogInfo(msg='Physical AMR: dummy drive disabled; Isaac owns /patrol_fourwheel/cmd_vel subscription (Collision Monitor output).'))
    if mode=='navigation':
        out.append(include('nav2_bringup','bringup_launch.py',dict(common,
            map=str(repo/'maps/solvent_facility/solvent_facility_v2.yaml'),slam='False')))
    else:
        # Neither AMCL nor map_server may own map->odom or /map during mapping.
        out.append(include('slam_toolbox','online_async_launch.py',{
            'slam_params_file':str(cfg/'slam_toolbox.yaml'),'use_sim_time':'true'}))
        out.append(include('nav2_bringup','navigation_launch.py',common))
    out += [
        ExecuteProcess(cmd=[sys.executable,str(HERE/'patrol_visualizer.py'),
            '--points',str(points),'--config',str(capture),'--mode',mode],
            output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(tmp/f'{view}.rviz')],
             parameters=[sim],output='screen')]
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('repo_dir',default_value=str(HERE.parent)),
        DeclareLaunchArgument('mode',default_value='navigation'),
        DeclareLaunchArgument('view',default_value='auto'),
        DeclareLaunchArgument('initial_x',default_value='1.0'),
        DeclareLaunchArgument('initial_y',default_value='6.0'),
        DeclareLaunchArgument('initial_yaw',default_value='0.0'),
        DeclareLaunchArgument('speed',default_value=''),
        DeclareLaunchArgument('points',default_value=''),
        DeclareLaunchArgument('four_wheel',default_value='false'),
        OpaqueFunction(function=actions)])

