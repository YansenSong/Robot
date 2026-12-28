"""Start the complete Gazebo navigation stack under one launch service."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    simulation_share = get_package_share_directory('simulation')
    bringup_share = get_package_share_directory('robot_bringup')

    arguments = [
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('map_pgm'),
        DeclareLaunchArgument('globalmap_pcd'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        SetLaunchConfiguration('navigation_use_rviz', LaunchConfiguration('use_rviz')),
        DeclareLaunchArgument('world', default_value=os.path.join(
            simulation_share, 'gazebo', 'worlds', 'mini', 'mini.world')),
        DeclareLaunchArgument('enable_inspection_adapter', default_value='false'),
        DeclareLaunchArgument('inspection_provider_mode', default_value='external'),
        DeclareLaunchArgument(
            'gazebo_gui',
            default_value='true',
            description='Start Gazebo classic with its graphical client',
        ),
        DeclareLaunchArgument('localizer', default_value='liorf', choices=['liorf', 'fastlio2']),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                get_package_share_directory('robot_bringup'),
                'config', 'liorf_localization.yaml')),
    ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulation_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'publish_ekf_tf': 'false',
            'use_rviz': 'false',
            'gui': LaunchConfiguration('gazebo_gui'),
            'world': LaunchConfiguration('world'),
            'xfer_format': '1',
            'publish_freq': '10.0',
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'map_pgm': LaunchConfiguration('map_pgm'),
            'globalmap_pcd': LaunchConfiguration('globalmap_pcd'),
            'localizer': LaunchConfiguration('localizer'),
            'params_file': LaunchConfiguration('params_file'),
            'use_rviz': LaunchConfiguration('navigation_use_rviz'),
            'enable_inspection_adapter': LaunchConfiguration('enable_inspection_adapter'),
            'inspection_provider_mode': LaunchConfiguration('inspection_provider_mode'),
            'simulation_floor': 'true',
            'inspection_simulation_profile': 'true',
        }.items(),
    )

    # Let Gazebo spawn the robot and controllers before localization starts.
    delayed_navigation = TimerAction(period=5.0, actions=[navigation])

    return LaunchDescription(arguments + [gazebo, delayed_navigation])
