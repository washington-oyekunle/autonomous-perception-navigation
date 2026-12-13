# Engineering Roadmap

## M0 — Foundation
- [x] Define scope, package boundaries, and CI.
- [x] Add geometry, LiDAR, world, robot, mapping, planning, and control primitives.
- [x] Establish a passing automated test baseline.

## M1 — Reliable simulation
- [x] Add deterministic benchmark scenarios and repeatable time steps.
- [x] Measure travelled distance, collision events, and simulated time.
- [ ] Add configurable sensor and odometry noise.
- [ ] Add swept-footprint collision checking.

## M2 — Mapping and planning
- [x] Add occupancy mapping and conservative footprint inflation.
- [x] Add A* route planning and closed-loop waypoint following.
- [x] Measure navigation success and goal error.
- [ ] Add map save/load metadata and map-quality metrics.
- [ ] Feed online sensor maps into planning and add dynamic replanning.

## M3 — Visual perception
- [x] Add deterministic synthetic camera model.
- [x] Add colour-blob detection baseline.
- [x] Add nearest-neighbour multi-object tracking with missed-detection handling.
- [ ] Add real-image dataset evaluation and learned detector adapter.
- [ ] Fuse image detections with LiDAR range measurements.

## M4 — Localization and SLAM
- [ ] Add wheel odometry and IMU models.
- [ ] Implement localization baseline and sensor fusion.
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
