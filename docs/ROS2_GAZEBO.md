# ROS 2 and Gazebo integration

The optional workspace under `ros2_ws/src` contains:

- `apn_ros2_adapter`: a thin rclpy bridge publishing `/cmd_vel` and
  subscribing to `/scan`, `/odom`, and `/camera/image_raw`.
- `apn_description`: a basic URDF robot body with sensor mounting frames.
- `apn_gazebo`: a Gazebo Sim world with static obstacle geometry.
- `apn_bringup`: a launch entry point for the test world.

The adapter is deliberately optional and the Python core does not import ROS 2.
The supplied robot description is a geometry/frame starter, not a complete
actuated robot: wheel joints, ros_gz bridge configuration, sensor plugins,
controller manager configuration, TF publishers, and hardware interfaces must
be completed for the chosen ROS 2 / Gazebo distribution.

## Build in a sourced ROS 2 environment

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch apn_bringup simulation.launch.py
```

Gazebo Harmonic and ROS 2 Jazzy are the intended reference combination.
Exact plugin and bridge package names can vary by distribution.
