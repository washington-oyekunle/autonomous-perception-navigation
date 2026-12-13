# Autonomous Perception & Navigation

A simulation-first robotics research platform for environmental perception,
mapping, localization, planning, and autonomous navigation.

**Current status:** Milestone 2 / early Milestone 3–4 foundation  
**Language:** Python 3.11+  
**Core dependencies:** Python standard library only  
**Version:** 0.3.0

## What works today

- Differential-drive robot simulation with intermediate-sample collision checks.
- Configurable 2D LiDAR ray casting.
- Log-odds occupancy mapping from range scans, with save/load and quality metrics.
- 8-connected A* planning with unknown-space and diagonal-corner safeguards.
- Robot-footprint obstacle inflation for conservative route planning.
- Closed-loop waypoint navigation in a deterministic corridor benchmark.
- **Online-map replanning mode** (plan from the robot’s own occupancy grid).
- Wheel odometry with optional Gaussian noise and pose-error reporting.
- Synthetic pinhole camera, colour-blob object detection, and multi-object tracking.
- Geometric camera–LiDAR association (fusion interface).
- IMU noise/bias model, planar EKF, and Monte-Carlo range localization.
- Learned detector adapter for optional Ultralytics YOLO weights.
- 2-D LiDAR ICP scan matching, keyframe SLAM, and loop-closure pose-graph relaxation.
- KITTI odometry sequence reader and ATE benchmark runner (external data required).
- Dynamic obstacles, LiDAR reactive avoidance, and recovery state machine.
- ROS 2 closed-loop goal follower publishing velocity, occupancy map, and estimated pose.
- Per-run JSON metrics and automated tests in GitHub Actions.

## Quick start

```bash
python -m venv .venv
# Activate the environment, then:
python -m pip install -e ".[dev]"
pytest
apn-demo
apn-navigate
apn-navigate --mode online
apn-perception
apn-fusion
apn-slam-eval
apn-dynamic
```

Optional occupancy-grid plot:

```bash
python -m pip install -e ".[visualization]"
apn-demo --plot
```

## Navigation benchmark

`apn-navigate` runs a deterministic environment with alternating wall openings.
It builds a conservative ground-truth planning map (default), computes an A*
route, follows it with a bounded differential-drive controller, and independently
integrates simulated LiDAR scans into an online occupancy grid.

Use `--mode online` to enable periodic replanning from the robot’s own map
(unknown cells remain blocked). Parallel wheel odometry reports dead-reckoning
error against simulator ground truth.

The report includes success, simulated time, travelled distance, final goal
error, collision events, route size, mapped occupied cells, replan count,
odometry error, and map coverage ratio.

**Important experimental boundary:** ground-truth mode still uses simulator
geometry for the initial plan. Online mode uses the sensor-built map for
replanning but does not yet include full SLAM or localization feedback into
control. Neither should be described as finished real-world autonomy.

## Localization

The IMU model provides noisy yaw-rate and forward-acceleration samples.
The planar EKF fuses velocity prediction with absolute pose fixes and estimates
gyro bias. The particle filter performs Monte-Carlo localization from known-map
range observations. These are algorithm baselines, not production-grade sensor
calibration or a full 3D inertial navigation stack.

## Learned detector

Install `python -m pip install -e ".[learned]"` to enable the optional
Ultralytics YOLO adapter. Supply a compatible model weights file and an image
path or RGB array. Model weights and datasets are not bundled in this repository.

## SLAM evaluation

`apn-slam-eval` scores trajectory error and occupancy-map quality against
simulator ground truth. It integrates scans at estimated poses, then reports
trajectory RMSE, map precision/recall/F1/IoU, and known-cell coverage. The
current harness does not implement loop closure or pose-graph optimization.

## Dynamic obstacles and recovery

The simulator supports translating obstacles. A LiDAR reactive layer slows or
stops the robot near hazards, while a deterministic recovery state machine
backs up, rotates, and cools down after repeated blocked motion.
Run `apn-dynamic` for the integrated moving-obstacle scenario.

## ROS 2 / Gazebo

Optional starter assets live in `ros2_ws/src`. See
[docs/ROS2_GAZEBO.md](docs/ROS2_GAZEBO.md). The bridge and world are integration
scaffolding; robot actuation plugins and sensor bridge configuration remain
distribution-specific setup work.

## Visual perception & fusion baseline

`apn-perception` renders a deterministic synthetic camera frame, segments red
landmark blobs, and associates detections over consecutive frames.

`apn-fusion` demonstrates nearest-neighbour association of visual tracks with
LiDAR range returns in the robot frame. This validates the fusion interface;
it is not a trained detector or a full multi-hypothesis tracker.

## Architecture

- `models.py`: shared pose, point, and scan types.
- `simulation/`: world, robot, LiDAR, and benchmark scenarios.
- `mapping/`: log-odds occupancy grid with serialization.
- `planning/`: A* path search and grid-to-world conversion.
- `navigation/`: waypoint control and closed-loop experiment runner.
- `localization/`: wheel odometry and dead-reckoning estimates.
- `perception/`: camera, detector, tracker, and fusion helpers.

## Roadmap

See [docs/ROADMAP.md](docs/ROADMAP.md) for the full engineering plan.

- [x] Simulation, robot, and LiDAR foundation
- [x] Occupancy mapping and A* path planning
- [x] Footprint-aware planning and closed-loop navigation benchmark
- [x] Online-map-driven replanning (baseline)
- [x] Wheel odometry with configurable noise
- [x] Map save/load and coverage metrics
- [x] Synthetic camera, detections, tracking, and LiDAR association
- [ ] Learned / real-image detector adapter
- [ ] IMU model and multi-sensor localization (EKF / particle filter)
- [ ] Full SLAM evaluation against simulator ground truth
- [ ] Dynamic obstacle avoidance and recovery behaviours
- [ ] ROS 2 / Gazebo adapters

## Safety

This is research software running in simulation. It is not certified for physical
robots. Hardware operation requires independent emergency stops, conservative
speed and workspace limits, sensor-failure handling, hardware-in-the-loop tests,
and a documented safety review.

## License

MIT. See [LICENSE](LICENSE).
