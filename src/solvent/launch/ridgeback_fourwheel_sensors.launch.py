"""Opt-in sensor stack for the four-wheel master; no motion authority or controller.

The Isaac runtime and fused odom publisher must run separately. Use the isolated
isaac_sim/scripts/fourwheel/run.sh for the complete executable diagnostic.
"""
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _stack(context):
    """Select one map source; do not start a legacy drive or Nav2 local controller."""
    mode = LaunchConfiguration('mode').perform(context)
    repo = Path(LaunchConfiguration('repo_dir').perform(context)).expanduser().resolve()
    share = Path(get_package_share_directory('solvent'))
    sim = {'use_sim_time': True}
    actions = [Node(package='solvent', executable='ridgeback_scan_adapter', parameters=[sim])]
    if mode == 'slam':
        slam = Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py'
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam)),
            launch_arguments={'use_sim_time': 'true', 'slam_params_file': str(share/'config/ridgeback_fourwheel_slam.yaml')}.items()))
        return actions
    if mode != 'nav':
        raise ValueError('mode must be nav or slam')
    map_path = repo/'maps/solvent_facility/solvent_facility_v2.yaml'
    if not map_path.is_file():
        raise FileNotFoundError(map_path)
    params = yaml.safe_load((share/'config/ridgeback_nav2_spill_test.yaml').read_text())
    params['amcl']['ros__parameters'].update(set_initial_pose=True, initial_pose={'x':1.,'y':6.,'z':0.,'yaw':0.},
        robot_model_type='nav2_amcl::DifferentialMotionModel',resample_interval=1)
    params['map_server']['ros__parameters']['yaml_filename'] = str(map_path)
    # No controller/behavior/BT Navigator: mixed vx/wz output is unsupported.
    keep = ('amcl','amcl_map_client','amcl_rclcpp_node','map_server','planner_server',
            'planner_server_rclcpp_node','global_costmap','global_costmap_client','global_costmap_rclcpp_node')
    with tempfile.NamedTemporaryFile(mode='w', prefix='fourwheel_nav_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump({k:params[k] for k in keep if k in params}, f)
        config_path = Path(f.name)
    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: config_path.unlink(missing_ok=True))))
    localization = Path(get_package_share_directory('nav2_bringup'))/'launch/localization_launch.py'
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(localization)),
        launch_arguments={'map':str(map_path),'params_file':str(config_path),'use_sim_time':'true','autostart':'true','use_composition':'False'}.items()))
    actions.append(Node(package='nav2_planner',executable='planner_server', parameters=[str(config_path)]))
    actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_fourwheel_planner',
        parameters=[sim, {'autostart':True,'node_names':['planner_server']}]))
    return actions


def generate_launch_description():
    """Start either existing map localization + global planning, or SLAM Toolbox."""
    return LaunchDescription([
        DeclareLaunchArgument('repo_dir',description='Path to the A_2_Rokey source checkout'),
        DeclareLaunchArgument('mode',default_value='nav'),
        OpaqueFunction(function=_stack),
    ])
