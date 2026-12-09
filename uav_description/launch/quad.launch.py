from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    model_name_arg = DeclareLaunchArgument(
        'model',
        default_value='pifly',
        choices=['proxy', 'pifly', 'mujoco'],
    )

    model_name = LaunchConfiguration('model')

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        choices=['true', 'false'],
        description='run the MuJoCo simulation without visualisation',
    )

    robot_description = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('uav_description'), 'urdf', 'quad.urdf.xacro',]),
        ' model:=', model_name,
        ' headless:=', LaunchConfiguration('headless'),
    ])

    robot_controllers = PathJoinSubstitution([
        FindPackageShare('uav_description'), 'config', 'quad_controllers.yaml',
    ])

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
        ],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_controllers],
        output='screen',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        arguments=[
            '--ros-args',
            '--log-level', 'controller_manager:=warn',
            '--log-level', 'resource_manager:=warn',
            # '--log-level', 'controller_manager.hardware_component.sensor.imu:=debug',
            # '--log-level', 'controller_manager.hardware_component.sensor.rc:=debug',
            # '--log-level', 'control_allocation:=debug',
            # '--log-level', 'angular_velocity:=debug',
            # '--log-level', 'angular_position:=debug',
            # '--log-level', 'attitude:=debug',
            '--log-level', 'attitude_mode:=debug',
        ],
    )

    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        arguments=[
            '--param-file', robot_controllers,
            '--activate-as-group',
            'imu_sensor_broadcaster',
            'magnetometer_broadcaster',
            'fusion',
            'fusion_sensor_broadcaster',
            'rotor_state_broadcaster',
            'rc_broadcaster',
            'pose_broadcaster',
        ],
    )

    controller_spawner_inactive = Node(
        package='controller_manager',
        executable='spawner',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        arguments=[
            '--param-file', robot_controllers,
            '--inactive',
            'control_allocation',
            'angular_velocity',
            'angular_position',
            'attitude',
            'attitude_mode',
            'position',
            'position_mode',
        ],
    )

    mode_manager_node = Node(
        package='uav_mode_manager',
        executable='mode_manager_node',
        name='mode_manager',
        output='screen',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        parameters=[
            {'mode_channel_id': 6},
            {'modes': ['none', 'attitude', 'position']},
            {'mode_controllers': {
                'attitude': [
                    'control_allocation', 'angular_velocity', 'angular_position', 'attitude_mode',
                ],
                'position': [
                    'control_allocation', 'angular_velocity', 'angular_position', 'position',
                    'position_mode',
                ],
            }},
        ],
        remappings=[
            ('~/names', '/rc_broadcaster/names'),
            ('~/values', '/rc_broadcaster/values'),
        ],
    )

    return LaunchDescription([
        model_name_arg,
        headless_arg,
        robot_state_publisher_node,
        ros2_control_node,
        controller_spawner,
        controller_spawner_inactive,
        mode_manager_node,
    ])
