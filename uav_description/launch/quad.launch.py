from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    AndSubstitution, Command, EqualsSubstitution, FindExecutable, LaunchConfiguration,
    OrSubstitution, PathJoinSubstitution,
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

    rc_arg = DeclareLaunchArgument(
        'rc',
        default_value='auto',
        choices=['auto', 'proxy', 'sbus', 'crsf'],
        description='source of the RC channels: ROS topic (proxy), S.BUS receiver (sbus) or '
                    'CRSF receiver with telemetry (crsf); auto: crsf for pifly, otherwise proxy',
    )

    robot_description = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('uav_description'), 'urdf', 'quad.urdf.xacro',]),
        ' model:=', model_name,
        ' headless:=', LaunchConfiguration('headless'),
        ' rc:=', LaunchConfiguration('rc'),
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
        ],
    )

    telemetry_spawner = Node(
        package='controller_manager',
        executable='spawner',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        arguments=[
            '--param-file', robot_controllers,
            'telemetry_forward',
        ],
    )

    # the error counters only exist for the I2C drivers of the real drone
    i2c_error_spawner = Node(
        package='controller_manager',
        executable='spawner',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        arguments=[
            '--param-file', robot_controllers,
            'i2c_error_broadcaster',
        ],
        condition=IfCondition(EqualsSubstitution(model_name, 'pifly')),
    )

    # The telemetry uses the state interfaces of 'fusion', which has to be active before. The
    # command interfaces only exist for the CRSF receiver, which is the default ('auto') for pifly.
    use_crsf = OrSubstitution(
        EqualsSubstitution(LaunchConfiguration('rc'), 'crsf'),
        AndSubstitution(
            EqualsSubstitution(LaunchConfiguration('rc'), 'auto'),
            EqualsSubstitution(model_name, 'pifly'),
        ),
    )
    telemetry_spawner_handler = RegisterEventHandler(
        OnProcessExit(target_action=controller_spawner, on_exit=[telemetry_spawner]),
        condition=IfCondition(use_crsf),
    )

    mode_manager_node = Node(
        package='uav_mode_manager',
        executable='mode_manager_node',
        name='mode_manager',
        output='screen',
        additional_env={'RCUTILS_COLORIZED_OUTPUT': '1'},
        parameters=[
            {'arm_channel_id': 5},
            {'mode_channel_id': 6},
            {'modes': ['none', 'attitude', '']},
            {'mode_controllers': {
                'attitude': [
                    'control_allocation', 'angular_velocity', 'angular_position', 'attitude_mode',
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
        rc_arg,
        robot_state_publisher_node,
        ros2_control_node,
        controller_spawner,
        controller_spawner_inactive,
        i2c_error_spawner,
        telemetry_spawner_handler,
        mode_manager_node,
    ])
