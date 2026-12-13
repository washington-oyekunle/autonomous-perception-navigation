# Engineering Roadmap

## M0 — Foundation
- [x] Define scope, package boundaries, and CI.
- [x] Add geometry, LiDAR, world, robot, mapping, planning, and control primitives.
- [x] Establish automated tests and static analysis.

## M1 — Reliable simulation and navigation
- [x] Deterministic benchmark scenarios and repeatable time steps.
- [x] Swept-footprint collision approximation.
- [x] Online occupancy mapping, replanning, and odometry error metrics.
- [x] Dynamic obstacle simulation and LiDAR reactive avoidance.
- [x] Backup / rotate / cooldown recovery state machine.
- [ ] Add multi-agent and richer moving-obstacle scenarios.

## M2 — Visual perception
- [x] Synthetic camera and colour segmentation baseline.
- [x] Multi-object tracking and camera–LiDAR association.
- [x] Optional Ultralytics learned detector adapter for real images.
- [ ] Evaluate learned models on a documented real-image dataset with precision/recall and latency.
- [ ] Calibrate camera intrinsics/extrinsics and perform semantic sensor fusion.

## M3 — Localization and SLAM evaluation
- [x] Wheel odometry with configurable noise.
- [x] Planar IMU model with bias and Gaussian noise.
- [x] EKF prediction/update baseline with gyro-bias estimation.
- [x] Monte-Carlo range-based particle-filter localization baseline.
- [x] Trajectory RMSE and occupancy-map precision/recall/F1/IoU against simulator truth.
- [x] Implement point-to-point ICP scan matching, sequential pose constraints, ICP-verified loop closures, and pose-graph relaxation.
- [ ] Run multi-seed benchmark sweeps and publish aggregate reports.

## M4 — ROS 2 / Gazebo
- [x] ROS 2 message bridge starter for cmd_vel, scan, odometry, and camera.
- [x] Differential-drive Gazebo model with LiDAR, camera, and IMU sensor assets.
- [x] Gazebo world, ROS topic bridge configuration, and launch package.
- [ ] Validate workspace build and launch on a real ROS 2 Jazzy + Gazebo Harmonic installation.
- [x] Add an APN ROS 2 goal-following node with scan/odometry inputs, velocity output, occupancy-grid publication, stale-sensor stop, and SLAM pose output.\n- [ ] Validate TF, controller, and sensor plugin configuration on ROS 2 Jazzy + Gazebo Harmonic.
- [ ] Add bag recording/replay and hardware-in-the-loop harness.

## M5 — Autonomous exploration and research release\n- [x] Detect occupancy-grid frontiers and select reachable known-free exploration goals.\n- [ ] Add a mission executive for repeated frontier selection, progress monitoring, and completion detection.
- [ ] Benchmark against established localization and SLAM baselines.
- [ ] Profile CPU, memory, and real-time factor.
- [ ] Document failure modes, calibration, and safety case.
