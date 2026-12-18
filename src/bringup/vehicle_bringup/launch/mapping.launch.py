"""Live MID-360s mapping. No chassis or navigation nodes."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


LPMS_PORT = ('/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_'
             'IG12324004D002F-if00-port0')


def _include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())])


def _mapping(context, config):
    actions = []
    imu = LaunchConfiguration('imu_source').perform(context)
    if IfCondition(LaunchConfiguration('start_driver')).evaluate(context):
        actions.append(_include(
            'mid360_bringup', 'mid360.launch.py',
            config_file=LaunchConfiguration('lidar_config'), xfer_format='1', rviz='false'))
        if imu == 'lpms':
            actions.append(_include(
                'imu', 'lpms_ig1.launch.py', port=LaunchConfiguration('imu_port'),
                publish_static_tf='false'))
    actions.append(_include(
        'better_fastlio2', 'mapping_mid360.launch.py', imu_source=imu,
        use_sim_time='false', loop_closure=LaunchConfiguration('loop_closure')))
    actions.append(Node(
        package='rviz2', executable='rviz2', arguments=['-d', str(config / 'mapping.rviz')],
        condition=IfCondition(LaunchConfiguration('use_rviz'))))
    return actions


def generate_launch_description():
    config = Path(get_package_share_directory('vehicle_bringup')) / 'config'
    lidar = Path(get_package_share_directory('mid360_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('lidar_config', default_value=str(lidar / 'config' / 'MID360s_config.json')),
        DeclareLaunchArgument('imu_source', default_value='internal', choices=['internal', 'lpms']),
        DeclareLaunchArgument('imu_port', default_value=LPMS_PORT),
        DeclareLaunchArgument('start_driver', default_value='true',
                              description='Disable when sensor topics are already published.'),
        DeclareLaunchArgument('loop_closure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        OpaqueFunction(function=_mapping, args=[config]),
    ])
