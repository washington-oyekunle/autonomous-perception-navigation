# ROS 2 navigation pipeline

The ROS 2 navigation node consumes /scan, /odom, and /goal; publishes /cmd_vel, /map, and /apn/pose; and connects APN scan conversion, ICP pose refinement, occupancy mapping, and goal tracking.

Install APN's Python package into the same environment used by ROS 2, then build the workspace. From the repository root run `python3 -m pip install -e .` (or install the package in your ROS environment). Then build in ROS 2 Jazzy:

    cd ros2_ws
    colcon build --symlink-install
    source install/setup.bash
    ros2 run apn_ros2_adapter apn-navigation

Subscriptions: `/scan` (sensor_msgs/LaserScan), `/odom` (nav_msgs/Odometry), `/goal` (geometry_msgs/PoseStamped). Publications: /cmd_vel (geometry_msgs/Twist), /map (nav_msgs/OccupancyGrid), /apn/pose (geometry_msgs/PoseStamped).

Simulation-first only. The node is a direct-goal heading follower with reactive front-sector obstacle avoidance, not a Nav2 global planner or a full mission executive. It clamps velocity, stops on stale scans/odometry, and stops at the goal. The current implementation assumes odometry and map coordinates share a frame; a production deployment must add TF2 frame transforms, timestamp synchronization, QoS tuning, and validated sensor extrinsics. It does not replace Nav2 lifecycle management, localization monitoring, a safety-rated motor controller, or an independent emergency stop. The workspace has not been built or launched on a live ROS 2/Gazebo installation.
