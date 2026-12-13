# Hackathon submission and live demo

## One-line description

APN is a simulation-first autonomous robotics stack that turns 2-D LiDAR and odometry into a mapped environment, a corrected robot trajectory, and closed-loop goal navigation.

## What to demonstrate

Run the commands from a clean Python 3.11 environment:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev]"
pytest
apn-demo
apn-navigate --mode online
apn-dynamic
apn-slam-eval
```

If the terminal demo is part of judging, install the optional visualizer and run `apn-demo --plot`.

For ROS 2, use a machine with ROS 2 Jazzy, Gazebo Harmonic, `ros_gz`, and `colcon` installed. Follow [ROS2_NAVIGATION.md](ROS2_NAVIGATION.md). Do not make the live demo depend on ROS 2 unless you have already built and tested that exact environment.

## Suggested 3-minute walkthrough

1. **Perception and mapping (40 seconds):** show the simulated LiDAR scan and occupancy grid. Explain that each ray marks free cells and its return marks an occupied endpoint.
2. **Planning (40 seconds):** run `apn-navigate --mode online`. Explain A* global planning and the feedback controller.
3. **Dynamic environment (30 seconds):** run `apn-dynamic`. Point out obstacle avoidance and recovery attempts.\n4. **Exploration (20 seconds):** explain frontier detection and reachable free-space goal selection in `apn.planning.exploration`. This is a goal selector, not yet a continuous autonomous mission executive.
5. **SLAM architecture (40 seconds):** explain ICP scan registration, sequential relative-pose constraints, revisit proposals, ICP verification, and pose-graph relaxation.
6. **Engineering discipline (20 seconds):** show CI and explain the benchmark boundary: KITTI reader/runner exists, but the dataset has not been downloaded or executed in this environment; its current motion prior uses ground-truth poses.

## Technical explanation

- **Scan matching:** nearest-neighbour point-to-point ICP estimates a rigid planar transform from a current scan into the prior keyframe's world-frame point set.
- **Loop closure:** spatial proximity proposes old keyframes; a candidate is only accepted when ICP converges below the configured fitness threshold.
- **Pose graph:** sequential and loop constraints are optimized with an anchor-fixed weighted relaxation method.
- **Mapping:** scan endpoints are integrated into a log-odds occupancy grid.
- **ROS 2:** the goal follower consumes `/scan`, `/odom`, and `/goal`; publishes `/cmd_vel`, `/map`, and `/apn/pose`; and stops on stale sensor data.

## Honest limitations to state if asked

- The SLAM backend is a 2-D research baseline, not a production-grade graph-SLAM system. ICP is point-to-point; the optimizer is iterative relaxation, not sparse nonlinear least squares.
- The KITTI adapter projects Velodyne points into a planar scan. The runner currently uses KITTI ground-truth poses as the motion prior, so its output is an oracle-assisted registration diagnostic, not a fair autonomous odometry score. No real dataset results should be claimed until a downloaded sequence has actually been run with a documented sensor/odometry configuration.
- ROS 2/Gazebo code is present, but a successful colcon build and live runtime test on ROS 2 Jazzy/Gazebo Harmonic have not been recorded.
- This code is not safety-certified and must not control a physical robot without an independent emergency stop, watchdog, velocity limits, and hardware-specific safety validation.

## Questions judges may ask

**Why use ICP?** It is a transparent, dependency-light baseline for aligning overlapping 2-D point clouds. Its weaknesses under poor initialization, sparse geometry, and dynamic objects are documented.

**What is loop closure doing?** It detects a possible revisit from spatial proximity, verifies the candidate using scan registration, adds a relative-pose constraint, and re-optimizes the graph.

**What is actually evaluated?** The repository includes deterministic simulation tests and a KITTI data reader/benchmark runner. Do not present unexecuted KITTI metrics as experimental results.

**What would you improve next?** Point-to-line ICP, robust switchable loop constraints, covariance-aware sparse graph optimization, synchronized wheel/IMU priors for KITTI, and hardware-in-the-loop ROS 2 validation.

## Submission checklist

- [ ] Clone the public repository on a clean machine.
- [ ] Install from the README instructions.
- [ ] Run the full test suite and show the green CI run.
- [ ] Run each demo once before judging.
- [ ] Keep a screen recording of the successful simulation demo as backup.
- [ ] State which parts are simulated, which are algorithmic baselines, and which integrations remain unvalidated.
- [ ] Never claim real-world performance numbers without a reproducible dataset run.
