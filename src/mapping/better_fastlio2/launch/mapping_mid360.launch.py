"""Native MID-360 inputs; robot TF and fixed map->odom belong to bringup."""
import os
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('better_fastlio2')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'mid360_sim.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('loop_closure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=os.path.join(
            '/tmp/better_fastlio2', datetime.now().strftime('mid360_%Y%m%d_%H%M%S'))),
        Node(package='better_fastlio2', executable='fastlio_sam_mapping', output='screen',
             parameters=[LaunchConfiguration('config'), {
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'loop.loopClosureEnableFlag': ParameterValue(LaunchConfiguration('loop_closure'), value_type=bool),
                 'common.rootDir': ParameterValue([LaunchConfiguration('output_dir'), '/'], value_type=str),
             }]),
    ])
