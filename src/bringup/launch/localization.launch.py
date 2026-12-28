"""Launch FAST-LIO2 for prior-map localization and the map-to-odom identity TF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    default_params = os.path.join(
        bringup_share, 'config', 'fastlio2_localization.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    globalmap_pcd = LaunchConfiguration('globalmap_pcd')
    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_static',
        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    fastlio = Node(
        package='better_fastlio2', executable='fastlio_sam_mapping',
        name='fastlio2_localization', output='screen',
        parameters=[params_file,
                    {'use_sim_time': use_sim_time, 'localization.enabled': True,
                     'globalmap_pcd': globalmap_pcd}],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'globalmap_pcd', default_value='',
            description='Absolute path to GlobalMap.pcd'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='FAST-LIO2 parameter file'),
        map_to_odom,
        fastlio,
    ])
