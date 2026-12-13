"""Launch Gazebo Harmonic with the APN test world.

This launch file is a starter integration point. Robot spawning and sensor
plugins depend on the selected Gazebo ROS integration distribution.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration("world")
    default_world = PathJoinSubstitution([
        FindPackageShare("apn_gazebo"), "worlds", "apn_test_world.sdf"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world),
        ExecuteProcess(
            cmd=["gz", "sim", "-r", world],
            output="screen",
        ),
    ])
