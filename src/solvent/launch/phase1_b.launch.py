"""Start B-specific nodes. Isaac stage and Nav2 localization are external prerequisites."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=Path(get_package_share_directory('solvent')); cfg=share/'config'
    enabled=ParameterValue(LaunchConfiguration('enable_motion'),value_type=bool)
    confirmed=ParameterValue(LaunchConfiguration('simulation_preflight_confirmed'),value_type=bool)
    sim={'use_sim_time':True}
    return LaunchDescription([
        DeclareLaunchArgument('enable_motion',default_value='false'),
        DeclareLaunchArgument('simulation_preflight_confirmed',default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/vision.launch.py')),launch_arguments={'use_sim_time':'true'}.items()),
        GroupAction([SetRemap(src='/m0609/joint_command',dst='/phase1_b/arm_raw'), IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/arm_control.launch.py')),launch_arguments={'use_sim_time':'true'}.items())]),
        Node(package='solvent',executable='ridgeback_scan_adapter',parameters=[sim],output='screen'),
        Node(package='solvent',executable='ridgeback_drive',remappings=[('/cmd_vel','/phase1_b/authorized_cmd_vel')],parameters=[str(cfg/'ridgeback_drive.yaml'),sim],output='screen'),
        Node(package='solvent',executable='phase1_b_gate',parameters=[sim],output='screen'),
        Node(package='solvent',executable='phase1_b_nav',parameters=[str(cfg/'phase1_b.yaml'),str(cfg/'spill_navigation.yaml'),sim,{'enable_motion':enabled,'simulation_preflight_confirmed':confirmed}],output='screen'),
        Node(package='solvent',executable='phase1_b_clean',parameters=[str(cfg/'phase1_b.yaml'),sim,{'enable_motion':enabled,'simulation_preflight_confirmed':confirmed}],output='screen'),
        Node(package='solvent',executable='phase1_b',parameters=[str(cfg/'phase1_b.yaml'),str(cfg/'spill_navigation.yaml'),sim,{'enable_motion':enabled,'simulation_preflight_confirmed':confirmed}],output='screen'),
    ])
