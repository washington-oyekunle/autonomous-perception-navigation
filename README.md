# Autonomous Perception & Navigation

A simulation-first robotics research platform for autonomous environmental perception, mapping, localization, planning, and navigation.

**Current status:** Foundation / Milestone 0  
**Primary language:** Python 3.11+  
**Design principle:** Keep the core algorithms testable and simulator-independent. Integrate ROS 2 and physical hardware after the deterministic simulation baseline is reliable.

## Project goals

- Simulate a differential-drive mobile robot in a 2D environment.
- Generate range measurements from a configurable 2D LiDAR model.
- Build an occupancy grid from sensor observations.
- Plan collision-free paths with A*.
- Execute waypoint-following control while avoiding obstacles.
- Establish measurable baselines for mapping and navigation.
- Create clean interfaces for later camera perception, visual object tracking, SLAM, and ROS 2 integration.

## Architecture

```text
                 +---------------------------+
                 |       Application         |
                 | scenario / metrics / CLI  |
                 +-------------+-------------+
                               |
             +-----------------+-----------------+
             |                 |                 |
       +-----v------+   +------v------+   +------v------+
       | Perception |   |   Mapping   |   |  Planning   |
       | camera /   |   | occupancy   |   | A* / route  |
       | LiDAR      |   | grid        |   | planning    |
       +-----+------+   +------+------+   +------+------+
             |                 ^                 |
             |                 |                 v
       +-----v-----------------+-----------------v------+
       |              Navigation & Control              |
       +--------------------------+----------------------+
                                  |
                         +--------v--------+
                         |    Simulator    |
                         | world / robot   |
                         +-----------------+
```

## Repository layout

```text
src/apn/
  models.py                 Shared geometry and sensor models
  mapping/occupancy_grid.py Log-odds occupancy grid
  planning/astar.py         Grid-based A* path planner
  simulation/world.py       2D world and ray casting
  simulation/robot.py       Differential-drive robot model
  simulation/lidar.py       2D LiDAR sensor
  navigation/controller.py Waypoint-following controller
  app.py                    Runnable demonstration
tests/                      Unit and integration tests
docs/                       Architecture, roadmap, decisions
```

## Quick start

Requires Python 3.11 or newer.

```bash
python -m venv .venv
# Linux / macOS
source .venv/bin/activate
# Windows PowerShell
.venv\Scripts\Activate.ps1

python -m pip install -e ".[dev]"
pytest
apn-demo
```

The first demo is headless and deterministic. Visualization is an optional extra:

```bash
python -m pip install -e ".[visualization]"
apn-demo --plot
```

## Engineering principles

1. **Determinism:** Fixed seeds and explicit simulation time steps make experiments reproducible.
2. **Separation of concerns:** Sensor models, mapping, planning, control, and simulation have independent interfaces.
3. **Explicit coordinate conventions:** World coordinates are metres; angles are radians; grid indices are row/column.
4. **Fail safely:** The planner treats unknown cells as blocked by default. The demo does not command physical hardware.
5. **Evidence over claims:** Performance claims require repeatable benchmarks and recorded scenario parameters.

## Roadmap

- [x] Repository foundation and initial architecture
- [ ] M1: deterministic 2D world, differential-drive robot, LiDAR
- [ ] M2: occupancy mapping and map serialization
- [ ] M3: A* planning, waypoint controller, collision-aware simulation
- [ ] M4: camera perception and multi-object tracking
- [ ] M5: localization and SLAM evaluation
- [ ] M6: ROS 2 interfaces and Gazebo integration
- [ ] M7: benchmark suite, experiment reports, reproducible releases

See [docs/ROADMAP.md](docs/ROADMAP.md) and [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Safety and scope

This repository begins as a software simulation. It is not certified for real-world autonomous operation. Before connecting motors or operating near people, add independent emergency stops, speed and workspace limits, sensor-failure handling, hardware-in-the-loop tests, and a documented safety review.

## License

MIT. See [LICENSE](LICENSE).
