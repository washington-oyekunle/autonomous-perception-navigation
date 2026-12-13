# Autonomous Perception & Navigation

A simulation-first robotics research platform for environmental perception,
mapping, localization, planning, and autonomous navigation.

**Current status:** Milestone 1 integration baseline  
**Language:** Python 3.11+  
**Core dependencies:** Python standard library only

## What works today

- Differential-drive robot simulation with footprint collision checks.
- Configurable 2D LiDAR ray casting.
- Log-odds occupancy mapping from range scans.
- 8-connected A* planning with unknown-space and diagonal-corner safeguards.
- Robot-footprint obstacle inflation for conservative route planning.
- Closed-loop waypoint navigation in a deterministic corridor benchmark.
- Per-run JSON metrics and automated tests in GitHub Actions.
- Synthetic pinhole camera, colour-blob object detection, and multi-object tracking.

## Quick start

```bash
python -m venv .venv
# Activate the environment, then:
python -m pip install -e ".[dev]"
pytest
apn-demo
apn-navigate
apn-perception
```

Optional occupancy-grid plot:

```bash
python -m pip install -e ".[visualization]"
apn-demo --plot
```

## Navigation benchmark

`apn-navigate` runs a deterministic environment with alternating wall openings.
It builds a conservative ground-truth planning map, computes an A* route,
follows it with a bounded differential-drive controller, and independently
integrates simulated LiDAR scans into an online occupancy grid.

The report includes success, simulated time, travelled distance, final goal
error, collision events, route size, and mapped occupied cells.

**Important experimental boundary:** the current planner uses ground-truth
geometry. The online LiDAR map is measured but is not yet used for planning.
This is deliberately not described as SLAM or fully sensor-driven autonomy.

## Visual perception baseline

`apn-perception` renders a deterministic synthetic camera frame, segments red
landmark blobs, and associates detections over consecutive frames. It reports
track IDs and image-space motion estimates. This validates the camera /
detector / tracker interfaces without heavyweight dependencies; it is not a
trained object detector and should not be confused with real-world visual
recognition accuracy.

## Architecture

- `models.py`: shared pose, point, and scan types.
- `simulation/`: world, robot, LiDAR, and benchmark scenarios.
- `mapping/`: log-odds occupancy grid.
- `planning/`: A* path search and grid-to-world conversion.
- `navigation/`: waypoint control and closed-loop experiment runner.

## Roadmap

- [x] Simulation, robot, and LiDAR foundation
- [x] Occupancy mapping and A* path planning
- [x] Footprint-aware planning and closed-loop navigation benchmark
- [ ] Camera image model, visual detections, and multi-object tracking
- [ ] Odometry, localization, and sensor fusion
- [ ] Online-map-driven replanning and dynamic obstacle avoidance
- [ ] SLAM evaluation against simulator ground truth
- [ ] ROS 2 / Gazebo adapters and reproducible benchmark reports

## Safety

This is research software running in simulation. It is not certified for physical
robots. Hardware operation requires independent emergency stops, conservative
speed and workspace limits, sensor-failure handling, hardware-in-the-loop tests,
and a documented safety review.

## License

MIT. See [LICENSE](LICENSE).
