# ROS 2 and Gazebo integration

The optional workspace under `ros2_ws/src` contains:

- `apn_ros2_adapter`: an rclpy bridge publishing `/cmd_vel` and subscribing
  to `/scan`, `/odom`, and `/camera/image_raw`.
- `apn_description`: a basic URDF body and sensor mounting frames.
- `apn_gazebo`: Gazebo Sim world, differential-drive robot model, LiDAR,
  camera and IMU sensors, plus a ROS/Gazebo topic bridge configuration.
- `apn_bringup`: a launch entry point that starts Gazebo, spawns the robot,
  and starts `ros_gz_bridge`.

The SDF model uses Gazebo Sim's differential-drive system plugin. The bridge
configuration expects ROS 2 Jazzy with Gazebo Harmonic and the matching
`ros_gz_sim` / `ros_gz_bridge` packages.

## Build

```bash
# In the repository root, inside a sourced ROS 2 Jazzy environment:
python -m pip install -e .
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch apn_bringup simulation.launch.py
```

The supplied robot description and bridge are integration baselines. Validate
the exact Gazebo plugin names and topic types against the installed distribution.
The APN bridge currently forwards ROS messages through callbacks; conversion to
APN-native scan/pose/image models and a closed-loop ROS navigation node remain
follow-up integration work. This is not a certified physical robot stack.
