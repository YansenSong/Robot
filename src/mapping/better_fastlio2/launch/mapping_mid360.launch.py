"""MID-360s mapping from live CustomMsg and IMU topics."""
import os
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('better_fastlio2')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'mid360_internal.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('loop_closure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=os.path.join(
            '/tmp/better_fastlio2', datetime.now().strftime('mid360_%Y%m%d_%H%M%S'))),
        DeclareLaunchArgument('imu_source', default_value='internal', choices=['internal', 'lpms']),
        OpaqueFunction(function=_mapper, args=[share]),
    ])


def _mapper(context, share):
    configs = [LaunchConfiguration('config')]
    if LaunchConfiguration('imu_source').perform(context) == 'lpms':
        configs.append(os.path.join(share, 'config', 'mid360_lpms.yaml'))
    return [
        Node(package='better_fastlio2', executable='fastlio_sam_mapping', output='screen',
             parameters=[*configs, {
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'loop.loopClosureEnableFlag': ParameterValue(LaunchConfiguration('loop_closure'), value_type=bool),
                 'common.rootDir': ParameterValue([LaunchConfiguration('output_dir'), '/'], value_type=str),
             }]),
    ]
