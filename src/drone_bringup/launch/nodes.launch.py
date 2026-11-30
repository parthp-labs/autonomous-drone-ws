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
        [bringup_share, '..', '..', '..', '..'])

    # YOLO must use the virtual environment containing Ultralytics.
    default_perception_python = PathJoinSubstitution(
        [workspace_root, 'ai_env', 'bin', 'python3',])

    perception_python = LaunchConfiguration('perception_python')

    return LaunchDescription([
        DeclareLaunchArgument(
            'perception_python',
            default_value=default_perception_python,
            description='Python interpreter for the YOLO perception node',
        ),

        # MAVLink bridge
        Node(
            package='drone_mavlink',
            executable='mavlink_bridge',
            name='mavlink_bridge',
            output='screen',
        ),

        # Camera driver
        Node(
            package='drone_sensors',
            executable='camera_driver',
            name='camera_driver',
            output='screen',
        ),

        # YOLO perception - explicitly use ai_env Python
        Node(
            package='drone_perception',
            executable='object_detector',
            name='object_detector',
            prefix=perception_python,
            output='screen',
        ),

        # Health monitor
        Node(
            package='drone_mission',
            executable='health_monitor',
            name='health_monitor',
            output='screen',
        ),

        # Mission manager
        Node(
            package='drone_mission',
            executable='mission_manager',
            name='mission_manager',
            output='screen',
        ),

        # GCS backend
        Node(
            package='drone_gcs',
            executable='gcs_backend',
            name='gcs_backend',
            output='screen',
        ),

        # Camera streamer
        Node(
            package='drone_gcs',
            executable='camera_streamer',
            name='camera_streamer',
            output='screen',
        ),

    ])
