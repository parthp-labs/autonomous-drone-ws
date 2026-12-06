import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # Locate the workspace root from the installed package.
    bringup_share = FindPackageShare('drone_bringup')

    workspace_root = PathJoinSubstitution(
        [bringup_share, '..', '..', '..', '..']
    )

    # Shared Python interpreter for all NIDAR ROS nodes.
    default_python = PathJoinSubstitution(
        [os.path.expanduser('~'), 'nidar-venv', 'bin', 'python3']
    )

    python_executable = LaunchConfiguration('python_executable')
    mavlink_connection_string = LaunchConfiguration('mavlink_connection_string')
    mavlink_baud = LaunchConfiguration('mavlink_baud')

    return LaunchDescription([

        DeclareLaunchArgument(
            'python_executable',
            default_value=default_python,
            description='Python interpreter for all NIDAR ROS nodes',
        ),
        DeclareLaunchArgument(
            'mavlink_connection_string',
            default_value='udpin:127.0.0.1:14551',
            description='MAVLink connection string (SITL or hardware)',
        ),
        DeclareLaunchArgument(
            'mavlink_baud',
            default_value='57600',
            description='MAVLink serial baud rate',
        ),

        # MAVLink bridge
        Node(
            package='drone_mavlink',
            executable='mavlink_bridge',
            name='mavlink_bridge',
            prefix=python_executable,
            parameters=[{
                'connection_string': mavlink_connection_string,
                'baud': mavlink_baud,
            }],
            output='screen',
        ),

        # Camera driver
        Node(
            package='drone_sensors',
            executable='camera_driver',
            name='camera_driver',
            prefix=python_executable,
            output='screen',
        ),

        # Object detection
        Node(
            package='drone_perception',
            executable='object_detector',
            name='object_detector',
            prefix=python_executable,
            output='screen',
        ),

        # Health monitor
        Node(
            package='drone_mission',
            executable='health_monitor',
            name='health_monitor',
            prefix=python_executable,
            output='screen',
        ),

        # Mission manager
        Node(
            package='drone_mission',
            executable='mission_manager',
            name='mission_manager',
            prefix=python_executable,
            output='screen',
        ),

        # GCS backend
        Node(
            package='drone_gcs',
            executable='gcs_backend',
            name='gcs_backend',
            prefix=python_executable,
            output='screen',
        ),

        # Camera streamer
        Node(
            package='drone_gcs',
            executable='camera_streamer',
            name='camera_streamer',
            prefix=python_executable,
            output='screen',
        ),

    ])
