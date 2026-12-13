# Architecture

## System boundary

The project is a modular robotics stack with a deterministic 2D simulator as its first execution environment. Core algorithms must not depend on ROS 2, Gazebo, a camera driver, or a physical robot.

## Coordinate conventions

- World frame: right-handed 2D Cartesian frame.
- Position: metres.
- Heading: radians, counter-clockwise from positive X.
- Linear velocity: metres per second.
- Angular velocity: radians per second.
- Grid storage: `cells[row][column]`; row increases with world Y.
- Grid origin: lower-left corner of cell (0, 0).

## Components

- **Simulation:** world geometry, robot kinematics, collision checks, simulated sensors.
- **Perception:** camera and range observations, typed detections and geometric measurements.
- **Mapping:** probabilistic occupancy representation using log odds and ray traversal.
- **Localization:** pose estimation from odometry and sensors. Ground truth belongs only to simulation/evaluation.
- **Planning:** global route computation with explicit unknown-space and clearance policies.
- **Navigation:** route tracking, bounded velocity commands, replanning, and recovery.

## Data flow

1. Simulator advances by a fixed time step.
2. Sensors produce observations.
3. Perception extracts geometric or semantic observations.
4. Mapping updates the map.
5. Localization estimates pose.
6. Planning produces a route to the goal.
7. Control produces velocity commands.
8. Simulator applies commands subject to kinematics and collision constraints.

## Design constraints

- Keep domain models dependency-light.
- Use typed data models at module boundaries.
- Keep algorithms deterministic when given deterministic inputs.
- Separate ground truth from estimated state.
- Never treat unknown map cells as safe by default.
- Physical actuation requires an independent safety layer.
