from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_mock_hardware_arg = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Use mock hardware for testing'
    )

    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='',
        description='Path to ONNX policy model'
    )

    use_mock_hardware = LaunchConfiguration('use_mock_hardware')
    model_path = LaunchConfiguration('model_path')

    description_pkg = FindPackageShare('balancer_description')
    bringup_pkg = FindPackageShare('balancer_bringup')
    policy_pkg = FindPackageShare('balancer_policy')

    xacro_file = PathJoinSubstitution([description_pkg, 'urdf', 'balancer.urdf.xacro'])
    controllers_file = PathJoinSubstitution([bringup_pkg, 'config', 'controllers.yaml'])
    imu_filter_file = PathJoinSubstitution([bringup_pkg, 'config', 'imu_filter.yaml'])
    policy_params_file = PathJoinSubstitution([policy_pkg, 'config', 'policy_params.yaml'])

    robot_description = Command([
        'xacro ', xacro_file, ' use_mock_hardware:=', use_mock_hardware
    ])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            controllers_file,
        ],
        output='screen',
    )

    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    spawn_imu_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_sensor_broadcaster', '--controller-manager', '/controller_manager'],
    )

    # Mock: velocity controller
    spawn_velocity_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_velocity_controller', '--controller-manager', '/controller_manager'],
        condition=IfCondition(use_mock_hardware),
    )

    # Real: effort controller
    spawn_effort_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_effort_controller', '--controller-manager', '/controller_manager'],
        condition=UnlessCondition(use_mock_hardware),
    )

    imu_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[imu_filter_file],
        remappings=[
            ('imu/data_raw', 'imu_sensor_broadcaster/imu'),
        ],
        condition=UnlessCondition(use_mock_hardware),
    )

    policy_node = Node(
        package='balancer_policy',
        executable='policy_node',
        parameters=[
            policy_params_file,
            {'model_path': model_path},
        ],
        output='screen',
        condition=UnlessCondition(use_mock_hardware),
    )

    # Delay spawners until controller_manager is ready
    delayed_spawners = TimerAction(
        period=2.0,
        actions=[
            spawn_joint_state_broadcaster,
            spawn_imu_broadcaster,
            spawn_velocity_controller,
            spawn_effort_controller,
        ],
    )

    # Delay policy and imu filter until controllers are spawned
    delayed_nodes = TimerAction(
        period=4.0,
        actions=[
            imu_filter,
            policy_node,
        ],
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        model_path_arg,
        robot_state_publisher,
        controller_manager,
        delayed_spawners,
        delayed_nodes,
    ])
