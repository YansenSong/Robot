"""Display the TurtleBot4 chassis with this project's sensors, without Gazebo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('simulation')
    model = os.path.join(share, 'robot', 'turtlebot4', 'robot.xacro')
    config = os.path.join(share, 'robot', 'rviz', 'turtlebot4_model.rviz')
    namespace = LaunchConfiguration('namespace')
    description = ParameterValue(Command([FindExecutable(name='xacro'), ' ', model]), value_type=str)
    # Keep both the description and TF topics separate from the Ackermann robot.
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='model_publisher', namespace=namespace, output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': False}],
        remappings=remappings,
    )
    joints = Node(
        package='joint_state_publisher', executable='joint_state_publisher',
        name='model_joints', namespace=namespace, output='screen',
        parameters=[{'use_sim_time': False}], remappings=remappings,
    )
    viewer = Node(
        package='rviz2', executable='rviz2', name='model_viewer', namespace=namespace,
        arguments=['-d', config], parameters=[{'use_sim_time': False}],
        remappings=remappings, output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='turtlebot4_preview'),
        publisher, joints, viewer,
        RegisterEventHandler(OnProcessExit(
            target_action=viewer,
            on_exit=[EmitEvent(event=Shutdown(reason='TurtleBot4 model viewer closed'))],
        )),
    ])
