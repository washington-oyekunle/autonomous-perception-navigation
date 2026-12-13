"""Launch Gazebo Harmonic, spawn APN robot and bridge ROS topics."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration("world")
    default_world = PathJoinSubstitution([
        FindPackageShare("apn_gazebo"), "worlds", "apn_test_world.sdf"
    ])
    model = PathJoinSubstitution([
        FindPackageShare("apn_gazebo"), "models", "apn_robot", "model.sdf"
    ])
    bridge_config = PathJoinSubstitution([
        FindPackageShare("apn_gazebo"), "config", "bridge.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world),
        ExecuteProcess(cmd=["gz", "sim", "-r", world], output="screen"),
        TimerAction(
            period=5.0,
            actions=[ExecuteProcess(
                cmd=["ros2", "run", "ros_gz_sim", "create", "-world", "apn_test_world",
                     "-file", model, "-x", "1.0", "-y", "1.0"],
                output="screen",
            )],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": bridge_config}],
            output="screen",
        ),
    ])
