from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    keys = ['prior_cloud_directory', 'prior_poses', 'current_cloud_directory', 'current_poses', 'output_directory']
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value='/tmp/better_fastlio2/object_update/' if k == 'output_directory' else '') for k in keys],
        Node(package='better_fastlio2', executable='object_update', output='screen',
             parameters=[{'object_update.' + k: LaunchConfiguration(k) for k in keys}]),
    ])
