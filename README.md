# Autonomous Perception & Navigation

A simulation-first robotics research platform for 2-D perception, mapping, localization, SLAM, planning, and autonomous navigation.

**Language:** Python 3.11+  
**Core dependencies:** Python standard library  
**ROS integration:** Optional ROS 2 workspace

## Implemented capabilities

- Differential-drive simulation and configurable 2-D LiDAR.
- Log-odds occupancy mapping and map serialization.
- A* planning, waypoint control, dynamic-obstacle avoidance, and recovery.
- Wheel odometry, planar IMU model, EKF, and Monte-Carlo localization baselines.
- Camera perception, multi-object tracking, camera-LiDAR association, and optional YOLO adapter.
- 2-D LiDAR point-to-point ICP scan matching.
- Keyframe-based SLAM with sequential pose constraints and ICP-verified loop-closure proposals.
- Anchor-fixed weighted pose-graph relaxation.
- KITTI odometry sequence reader and ATE diagnostic runner.
- Frontier-based exploration goal selection using the occupancy grid and A*.\n- ROS 2 goal-following node connected to scan, odometry, goal, velocity, map, and SLAM-pose topics.

## Quick start

    python -m venv .venv
    python -m pip install -e ".[dev]"
    pytest
    apn-demo
    apn-navigate
    apn-slam-eval
    apn-dynamic

Optional perception model:

    python -m pip install -e ".[learned]"

## Hackathon demo\n\nSee [docs/HACKATHON_DEMO.md](docs/HACKATHON_DEMO.md) for a clean setup, reproducible demo sequence, technical explanation, judge Q&A, and an honest validation checklist.\n\n## SLAM backend and dataset benchmarking

The SLAM implementation is described in [docs/SLAM_BACKEND.md](docs/SLAM_BACKEND.md). It uses nearest-neighbour ICP to register scans, a pose graph to retain relative constraints, and spatially proposed revisits that must pass ICP fitness checks before becoming loop-closure edges.

Download a KITTI odometry sequence separately, then run:

    apn-kitti /data/kitti/sequences/00 --poses /data/kitti/poses/00.txt --max-frames 500 --output results/kitti-00.json

Velodyne XY returns are projected to a 720-bin planar scan. This is a 2-D diagnostic and discards vertical structure. The current runner uses KITTI ground-truth poses as its motion prior, so it is an oracle-assisted scan-registration diagnostic, not a fair autonomous odometry benchmark. For a defensible benchmark, replace the prior with synchronized wheel/IMU odometry and report both ATE and RPE across multiple sequences. Dataset files are not bundled.

## ROS 2 navigation

The ROS 2 adapter includes a closed-loop goal follower. It subscribes to `/scan`, `/odom`, and `/goal`; publishes `/cmd_vel`, `/map`, and `/apn/pose`; and feeds the optimized SLAM pose into goal tracking.

See [docs/ROS2_NAVIGATION.md](docs/ROS2_NAVIGATION.md) for ROS 2 Jazzy build and run instructions. The workspace has not yet been built or run in a live ROS 2/Gazebo environment.

## Experimental boundaries

This is research software, not certified physical-robot control. ICP is currently point-to-point, the pose-graph optimizer is iterative relaxation rather than sparse nonlinear least squares, and loop closure is based on spatial proximity plus ICP fitness. It still needs robust outlier rejection, submaps, covariance-aware optimization, calibration, and real sensor trials.

The KITTI runner has not been executed against downloaded dataset files in this environment. ROS 2/Gazebo build and runtime validation are also outstanding. Do not connect this stack to a physical robot without independent emergency stops, speed/workspace limits, watchdogs, collision testing, and a safety review.

## License

MIT. See [LICENSE](LICENSE).
