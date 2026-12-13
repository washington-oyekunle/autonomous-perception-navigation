# Engineering Roadmap

## M0 — Foundation
- [x] Define project scope and module boundaries.
- [x] Establish package, formatting, and test configuration.
- [x] Add geometry, LiDAR, world, robot, mapping, planning, and control primitives.
- [ ] Run CI and fix all failures.

## M1 — Reliable simulation
- [ ] Add continuous robot trajectories and deterministic scenario seeds.
- [ ] Add configurable sensor and odometry noise.
- [ ] Add swept-footprint collision checking.
- [ ] Add scenario configuration and repeatable experiments.
- [ ] Record collision count, distance travelled, and simulation time.

## M2 — Mapping
- [ ] Add a tunable inverse sensor model.
- [ ] Add map save/load format and metadata.
- [ ] Add multi-scan mapping and map quality metrics.
- [ ] Evaluate map error against simulator ground truth.

## M3 — Planning and navigation
- [ ] Add obstacle inflation for robot footprint.
- [ ] Add path smoothing and replanning.
- [ ] Add local obstacle avoidance and recovery behaviors.
- [ ] Evaluate success rate, path length, and time-to-goal.

## M4 — Visual perception
- [ ] Add camera model and synthetic image generation.
- [ ] Add object detector interface and baseline detector.
- [ ] Add multi-object tracking and confidence estimates.
- [ ] Fuse visual detections with range observations.

## M5 — Localization and SLAM
- [ ] Add wheel odometry and IMU models.
- [ ] Implement a localization baseline.
- [ ] Evaluate scan matching.
- [ ] Add a SLAM baseline and compare against ground truth.

## M6 — Robotics middleware
- [ ] Define ROS 2 message and node boundaries.
- [ ] Add ROS 2 adapters without coupling core algorithms to ROS.
- [ ] Integrate Gazebo simulation.
- [ ] Add recorded bag replay and hardware-in-the-loop harness.

## M7 — Research and release
- [ ] Define benchmark scenarios and baselines.
- [ ] Publish reproducible benchmark reports.
- [ ] Profile CPU and memory use.
- [ ] Document limitations, safety case, and known failure modes.
