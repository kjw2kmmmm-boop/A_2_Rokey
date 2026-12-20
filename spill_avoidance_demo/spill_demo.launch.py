"""Launch ONLY simulation navigation, detection, leak injection and RViz."""
import math
import sys
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
from configure import MODES, nav_params, rviz_params


def actions(context):
    v = lambda n: LaunchConfiguration(n).perform(context)
    repo = Path(v('repo_dir')).expanduser().resolve()
    cfg = repo / 'src/solvent/config'
    initial = tuple(float(v(n)) for n in ('initial_x','initial_y','initial_yaw'))
    speed = float(v('speed'))
    mode = v('mode')
    if mode not in MODES:
        raise ValueError(f'Invalid comparison mode: {mode}')
    if not all(map(math.isfinite, initial)) or not 0.03 <= speed <= 0.20:
        raise ValueError('invalid initial pose or demo speed (0.03–0.20 m/s)')
    maps = repo / 'maps/solvent_facility/solvent_facility_v2.yaml'
    tmp = Path(tempfile.mkdtemp(prefix='rokey_spill_demo_'))
    for name, src, transform in (
        ('nav2.yaml',cfg/'ridgeback_nav2_spill_test.yaml',lambda p:nav_params(p,initial,speed,mode)),
        ('demo.rviz',repo/'rviz/ridgeback_navigation.rviz',lambda p:rviz_params(p,mode))):
        (tmp/name).write_text(yaml.safe_dump(transform(yaml.safe_load(src.read_text())),sort_keys=False))
    nav = Path(get_package_share_directory('nav2_bringup'))/'launch/bringup_launch.py'
    sim = {'use_sim_time':True}
    def node(exe, file=None, extra=None):
        return Node(package='solvent', executable=exe, output='screen',
            parameters=[*([str(cfg/file)] if file else []),sim,*( [extra] if extra else [])])
    out = [
      node('ridgeback_scan_adapter'),
      node('ridgeback_drive','ridgeback_drive.yaml',{'max_linear_speed':speed}),
      IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav)),launch_arguments={
          'map':str(maps),'params_file':str(tmp/'nav2.yaml'),'use_sim_time':'true',
          'autostart':'true','slam':'False'}.items()),
      node('master_status','master_status.yaml'),
      node('leak_detector','leak_detector.yaml',{'publish_ui_topics':True}),
      node('leak_scenario','leak_scenario.yaml'),
      Node(package='rviz2',executable='rviz2',arguments=['-d',str(tmp/'demo.rviz')],
           parameters=[sim],output='screen')]
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('repo_dir',description='absolute path to Final repository'),
        DeclareLaunchArgument('initial_x',default_value='1.0'),
        DeclareLaunchArgument('initial_y',default_value='6.0'),
        DeclareLaunchArgument('initial_yaw',default_value='0.0'),
        DeclareLaunchArgument('speed',default_value='0.15'),
        DeclareLaunchArgument('mode',default_value='avoidance',choices=list(MODES)),
        OpaqueFunction(function=actions)])
