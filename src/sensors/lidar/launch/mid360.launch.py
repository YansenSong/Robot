from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    directory = Path(get_package_share_directory('mid360_bringup'))
    driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        output='screen',
        parameters=[{
            'xfer_format': ParameterValue(LaunchConfiguration('xfer_format'), value_type=int),
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': ParameterValue(LaunchConfiguration('publish_freq'), value_type=float),
            'output_data_type': 0,
            'frame_id': LaunchConfiguration('frame_id'),
            'user_config_path': LaunchConfiguration('config_file'),
        }],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=str(directory / 'config' / 'MID360s_config.json')),
        DeclareLaunchArgument('rviz_config', default_value=str(directory / 'rviz' / 'mid360.rviz')),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz visualization.'),
        DeclareLaunchArgument('xfer_format', default_value='0', description='0: PointCloud2; 1: Livox CustomMsg for FAST-LIO.'),
        DeclareLaunchArgument('publish_freq', default_value='10.0'),
        DeclareLaunchArgument('frame_id', default_value='livox_frame'),
        RegisterEventHandler(OnProcessExit(
            target_action=driver,
            on_exit=[EmitEvent(event=Shutdown(reason='LiDAR driver exited'))],
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=rviz,
            on_exit=[EmitEvent(event=Shutdown(reason='RViz closed'))],
        )),
        driver,
        rviz,
    ])
