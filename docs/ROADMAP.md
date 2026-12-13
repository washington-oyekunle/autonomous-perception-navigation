# Engineering Roadmap

## M0 — Foundation
- [x] Define scope, package boundaries, and CI.
- [x] Add geometry, LiDAR, world, robot, mapping, planning, and control primitives.
- [x] Establish a passing automated test baseline.

## M1 — Reliable simulation
- [x] Add deterministic benchmark scenarios and repeatable time steps.
- [x] Measure travelled distance, collision events, and simulated time.
- [x] Add configurable sensor and odometry noise (odometry implemented).
- [x] Add intermediate-sample (swept-footprint approximation) collision checking.

## M2 — Mapping and planning
- [x] Add occupancy mapping and conservative footprint inflation.
- [x] Add A* route planning and closed-loop waypoint following.
- [x] Measure navigation success and goal error.
- [x] Add map save/load metadata and map-quality metrics.
- [x] Feed online sensor maps into planning and add dynamic replanning (baseline).

## M3 — Visual perception
- [x] Add deterministic synthetic camera model.
- [x] Add colour-blob detection baseline.
- [x] Add nearest-neighbour multi-object tracking with missed-detection handling.
- [ ] Add real-image dataset evaluation and learned detector adapter.
- [x] Fuse image detections with LiDAR range measurements (geometric association).

## M4 — Localization and SLAM
- [x] Add wheel odometry model (with noise).
- [ ] Add IMU model.
- [ ] Implement localization baseline and sensor fusion (EKF / particle filter).
- [ ] Evaluate scan matching and SLAM against ground truth.

## M5 — Robotics middleware
- [ ] Define ROS 2 message and node boundaries.
- [ ] Add ROS 2 adapters without coupling core algorithms to ROS.
- [ ] Integrate Gazebo simulation and recorded bag replay.

## M6 — Research and release
- [ ] Define benchmark scenarios and baselines.
- [ ] Publish reproducible benchmark reports.
- [ ] Profile CPU and memory use.
- [ ] Document limitations, safety case, and known failure modes.
