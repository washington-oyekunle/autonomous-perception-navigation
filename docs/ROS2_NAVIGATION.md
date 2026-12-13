# ROS 2 navigation pipeline

The ROS 2 navigation node consumes /scan, /odom, and /goal; publishes /cmd_vel, /map, and /apn/pose; and connects APN scan conversion, ICP pose refinement, occupancy mapping, and goal tracking.

Build in ROS 2 Jazzy:

    cd ros2_ws
    colcon build --symlink-install
    source install/setup.bash
    ros2 run apn_ros2_adapter apn-navigation

Subscriptions: /scan (sensor_msgs/LaserScan), /odom (nav_msgs/Odometry), /goal (geometry_msgs/PoseStamped). Publications: /cmd_vel (geometry_msgs/Twist), /map (nav_msgs/OccupancyGrid), /apn/pose (geometry_msgs/PoseStamped).

Simulation-first only. The node clamps velocity, stops on stale scans/odometry, and stops at the goal. It does not replace Nav2 lifecycle management, localization monitoring, a safety-rated motor controller, or an independent emergency stop. Validate topics, TF, QoS, and Gazebo sensor plugins on the target ROS 2 distribution.
