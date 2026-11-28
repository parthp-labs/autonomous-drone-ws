from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare('drone_description')

    # Path to default xacro file and rviz configuration
    default_model_path = PathJoinSubstitution([pkg_share, 'urdf', 'drone.urdf.xacro'])
    default_rviz_config_path = PathJoinSubstitution([pkg_share, 'rviz', 'drone.rviz'])

    # Declare Launch Arguments
    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=default_model_path,
        description='Absolute path to drone xacro/urdf file'
    )

    rviz_arg = DeclareLaunchArgument(
        name='rviz_config',
        default_value=default_rviz_config_path,
        description='Absolute path to rviz config file'
    )

    use_gui_arg = DeclareLaunchArgument(
        name='gui',
        default_value='true',
        description='Flag to enable joint_state_publisher_gui (set false for headless/non-gui joint publisher)'
    )

    use_mesh_collision_arg = DeclareLaunchArgument(
        name='use_mesh_collision',
        default_value='false',
        description='Flag to use detailed mesh collision rather than fast segmented primitives'
    )

    # Robot Description command via xacro
    # ParameterValue(..., value_type=str) is required on Jazzy: without it the xacro output is parsed as YAML and fails
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                'xacro ', LaunchConfiguration('model'),
                ' use_mesh_collision:=', LaunchConfiguration('use_mesh_collision')
            ]),
            value_type=str)
    }

    # Robot State Publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # Joint State Publisher node (active when gui:=false)
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        condition=UnlessCondition(LaunchConfiguration('gui')),
        output='screen'
    )

    # Joint State Publisher GUI node (active when gui:=true)
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=IfCondition(LaunchConfiguration('gui')),
        output='screen'
    )

    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')]
    )

    return LaunchDescription([
        model_arg,
        rviz_arg,
        use_gui_arg,
        use_mesh_collision_arg,
        robot_state_publisher_node,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
