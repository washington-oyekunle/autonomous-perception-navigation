# Experiments and metrics

## Deterministic corridor navigation

Run:

```bash
apn-navigate
```

The baseline scenario contains three wall segments with alternating openings.
A conservative ground-truth occupancy grid is inflated by the robot footprint,
A* computes an 8-connected route, and a differential-drive controller follows
cell-centre waypoints. A simulated LiDAR scan is integrated into a separate
online occupancy grid at every time step.

The JSON report records:

- **success:** whether the robot reached the goal tolerance.
- **steps / simulated_seconds:** execution duration.
- **path_length_m:** distance actually travelled, not grid path cost.
- **final_goal_error_m:** Euclidean distance to the goal.
- **collision_events:** attempted forward commands rejected by collision checks.
- **planned_cells:** number of cells in the A* route.
- **mapped_occupied_cells:** occupied cells inferred by online LiDAR mapping.

This is a navigation-stack integration benchmark, not a SLAM result: the
planner uses ground-truth geometry in this milestone. The online map is
collected independently and is not yet fed back into planning.
