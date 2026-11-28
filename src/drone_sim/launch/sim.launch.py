import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('drone_sim')
    desc_share = get_package_share_directory('drone_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    args = [
        DeclareLaunchArgument('world', default_value='empty_world.sdf', description='world file inside drone_sim/worlds'),
        DeclareLaunchArgument('gui', default_value='true', description='false = headless gz server'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.02'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    # Lets Gazebo resolve package://drone_description/meshes/... and our worlds.
    env = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_share)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(sim_share, 'worlds')),
    ]

    gz_args = [
        PythonExpression(["'-r -v 2 ' + ('' if '", LaunchConfiguration('gui'), "' == 'true' else '-s --headless-rendering ')"]),
        PathJoinSubstitution([sim_share, 'worlds', LaunchConfiguration('world')]),
    ]
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )

    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(sim_share, 'urdf', 'drone_sim.urdf.xacro')]), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'nidar_drone',
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                            '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')])

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(sim_share, 'config', 'bridge.yaml'), 'use_sim_time': True}])

    rviz = Node(package='rviz2', executable='rviz2', output='screen', condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(sim_share, 'config', 'sim.rviz')], parameters=[{'use_sim_time': True}])

    return LaunchDescription(args + env + [gz, rsp, spawn, bridge, rviz])
