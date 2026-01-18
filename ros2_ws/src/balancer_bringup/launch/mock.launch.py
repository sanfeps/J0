"""Launch file for testing with mock hardware (no real robot needed)."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_pkg = FindPackageShare('balancer_bringup')

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([bringup_pkg, 'launch', 'robot.launch.py'])
        ]),
        launch_arguments={
            'use_mock_hardware': 'true',
        }.items(),
    )

    return LaunchDescription([
        robot_launch,
    ])
