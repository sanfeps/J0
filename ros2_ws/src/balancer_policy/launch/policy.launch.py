from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='',
        description='Path to ONNX model file'
    )

    inference_rate_arg = DeclareLaunchArgument(
        'inference_rate',
        default_value='100.0',
        description='Policy inference rate in Hz'
    )

    action_scale_arg = DeclareLaunchArgument(
        'action_scale',
        default_value='1.0',
        description='Scale factor for policy actions'
    )

    policy_params = PathJoinSubstitution([
        FindPackageShare('balancer_policy'), 'config', 'policy_params.yaml'
    ])

    policy_node = Node(
        package='balancer_policy',
        executable='policy_node',
        name='policy_node',
        parameters=[
            policy_params,
            {
                'model_path': LaunchConfiguration('model_path'),
                'inference_rate': LaunchConfiguration('inference_rate'),
                'action_scale': LaunchConfiguration('action_scale'),
            }
        ],
        output='screen',
    )

    return LaunchDescription([
        model_path_arg,
        inference_rate_arg,
        action_scale_arg,
        policy_node,
    ])
