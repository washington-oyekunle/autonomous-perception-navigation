"""Closed-loop navigation experiment for deterministic 2D scenarios.

Two planning modes are supported:

* ``ground_truth`` (default): plan once on a conservative ground-truth map.
  The robot still integrates LiDAR into an online map for evaluation.
* ``online``: plan initially on ground truth (bootstrap), then periodically
  replan on the robot's own occupancy grid. Unknown cells remain blocked.

Odometry estimates are tracked in parallel so localization error can be
reported without contaminating the simulator ground-truth pose.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import hypot

from apn.localization.odometry import OdometryConfig, WheelOdometry
from apn.mapping.occupancy_grid import OccupancyGrid
from apn.models import Pose2D
from apn.navigation.controller import WaypointController
from apn.planning.astar import astar, grid_path_to_world
from apn.simulation.lidar import Lidar2D, LidarConfig
from apn.simulation.robot import DifferentialDriveRobot
from apn.simulation.world import World2D


@dataclass(frozen=True, slots=True)
class NavigationMetrics:
    success: bool
    steps: int
    simulated_seconds: float
    path_length_m: float
    final_goal_error_m: float
    collision_events: int
    planned_cells: int
    mapped_occupied_cells: int
    replan_count: int = 0
    final_odom_error_m: float = 0.0
    map_coverage_ratio: float = 0.0
    planning_mode: str = "ground_truth"

    def to_dict(self) -> dict[str, bool | int | float | str]:
        return asdict(self)


def build_ground_truth_grid(
    world: World2D, resolution: float, robot_radius: float
) -> OccupancyGrid:
    """Rasterize obstacles and inflate them by the robot footprint.

    A half-cell diagonal margin makes the rasterization conservative around
    cell corners. The outer map boundary is also treated as an obstacle band.
    """
    width = round(world.width / resolution)
    height = round(world.height / resolution)
    grid = OccupancyGrid(width, height, resolution)
    for row in range(height):
        for col in range(width):
            grid.cells[row][col] = -5.0
            x = (col + 0.5) * resolution
            y = (row + 0.5) * resolution
            margin = robot_radius + resolution * 0.7072
            if x < margin or y < margin or x > world.width - margin or y > world.height - margin:
                grid.cells[row][col] = 5.0
                continue
            for obstacle in world.obstacles:
                nearest_x = max(obstacle.x_min, min(x, obstacle.x_max))
                nearest_y = max(obstacle.y_min, min(y, obstacle.y_max))
                if hypot(x - nearest_x, y - nearest_y) <= margin:
                    grid.cells[row][col] = 5.0
                    break
    return grid


def _inflate_online_for_planning(
    source: OccupancyGrid, robot_radius: float
) -> OccupancyGrid:
    """Produce a planning map from an online occupancy grid.

    Occupied cells are dilated by the robot radius. Unknown cells stay blocked
    (they remain near-zero log-odds and are treated as non-traversable by A*).
    Free cells that are too close to occupied cells are marked occupied.
    """
    planning = OccupancyGrid(
        source.width,
        source.height,
        source.resolution,
        origin_x=source.origin_x,
        origin_y=source.origin_y,
        occupied_threshold=source.occupied_threshold,
    )
    radius_cells = max(1, int(robot_radius / source.resolution) + 1)
    for row in range(source.height):
        for col in range(source.width):
            if source.is_occupied(row, col):
                for dr in range(-radius_cells, radius_cells + 1):
                    for dc in range(-radius_cells, radius_cells + 1):
                        if dr * dr + dc * dc > radius_cells * radius_cells:
                            continue
                        rr, cc = row + dr, col + dc
                        if 0 <= rr < planning.height and 0 <= cc < planning.width:
                            planning.cells[rr][cc] = 5.0
            elif source.is_free(row, col) and planning.cells[row][col] < 1.0:
                planning.cells[row][col] = -5.0
            # else leave at 0.0 → unknown / blocked by default in A*
    return planning


def run_navigation(
    world: World2D,
    start: Pose2D,
    goal: tuple[float, float],
    *,
    resolution: float = 0.1,
    dt: float = 0.1,
    max_steps: int = 3000,
    planning_mode: str = "ground_truth",
    replan_interval: int = 40,
    odometry_config: OdometryConfig | None = None,
) -> NavigationMetrics:
    """Plan and execute a waypoint route; return reproducible run metrics.

    Parameters
    ----------
    planning_mode:
        ``\"ground_truth\"`` or ``\"online\"``.
    replan_interval:
        Steps between online replans (only used when ``planning_mode=\"online\"``).
    odometry_config:
        Optional noise model for the parallel dead-reckoning estimate.
    """
    if planning_mode not in ("ground_truth", "online"):
        raise ValueError("planning_mode must be 'ground_truth' or 'online'")

    robot = DifferentialDriveRobot(start)
    truth = build_ground_truth_grid(world, resolution, robot.radius)
    start_cell = truth.world_to_grid(start.x, start.y)
    goal_cell = truth.world_to_grid(*goal)
    if start_cell is None or goal_cell is None:
        raise ValueError("Start and goal must lie inside the map")

    path = astar(truth, start_cell, goal_cell)
    if path is None:
        raise RuntimeError("No collision-free path exists for this scenario")
    waypoints = grid_path_to_world(path, truth)
    planned_cells = len(path)

    controller = WaypointController(
        max_linear_speed=robot.max_linear_speed * 0.75,
        max_angular_speed=robot.max_angular_speed * 0.75,
        position_tolerance=resolution * 1.25,
    )
    lidar = Lidar2D(LidarConfig(num_rays=91, range_max=6.0))
    online_map = OccupancyGrid(truth.width, truth.height, resolution)
    odom = WheelOdometry(start, odometry_config or OdometryConfig())

    previous = robot.pose
    distance_travelled = 0.0
    collisions = 0
    waypoint_index = 1 if len(waypoints) > 1 else 0
    success = False
    steps = 0
    replan_count = 0

    for steps in range(1, max_steps + 1):
        scan = lidar.scan(world, robot.pose)
        online_map.integrate_scan(robot.pose, scan)

        if (
            planning_mode == "online"
            and steps % replan_interval == 0
            and steps > replan_interval
        ):
            planning_map = _inflate_online_for_planning(online_map, robot.radius)
            current_cell = planning_map.world_to_grid(robot.pose.x, robot.pose.y)
            goal_cell_online = planning_map.world_to_grid(*goal)
            if current_cell is not None and goal_cell_online is not None:
                # Seed free space near the robot so A* can start.
                cr, cc = current_cell
                if not planning_map.is_free(cr, cc) and not planning_map.is_occupied(cr, cc):
                    planning_map.cells[cr][cc] = -5.0
                new_path = astar(planning_map, current_cell, goal_cell_online, allow_unknown=False)
                if new_path is not None and len(new_path) > 1:
                    waypoints = grid_path_to_world(new_path, planning_map)
                    planned_cells = len(new_path)
                    waypoint_index = 1
                    replan_count += 1

        while waypoint_index < len(waypoints) - 1:
            wx, wy = waypoints[waypoint_index]
            if hypot(wx - robot.pose.x, wy - robot.pose.y) > resolution * 1.8:
                break
            waypoint_index += 1

        command = controller.command(robot.pose, waypoints[waypoint_index])
        previous = robot.pose
        robot.step(command.linear, command.angular, dt, world)
        odom.integrate(command.linear, command.angular, dt)
        moved = hypot(robot.pose.x - previous.x, robot.pose.y - previous.y)
        distance_travelled += moved
        if command.linear > 0.05 and moved < 1e-10:
            collisions += 1

        if hypot(goal[0] - robot.pose.x, goal[1] - robot.pose.y) <= 0.25:
            success = True
            break

    goal_error = hypot(goal[0] - robot.pose.x, goal[1] - robot.pose.y)
    odom_err, _ = odom.pose_error(robot.pose)
    quality = online_map.quality_metrics()
    return NavigationMetrics(
        success=success,
        steps=steps,
        simulated_seconds=steps * dt,
        path_length_m=distance_travelled,
        final_goal_error_m=goal_error,
        collision_events=collisions,
        planned_cells=planned_cells,
        mapped_occupied_cells=int(quality["occupied_cells"]),
        replan_count=replan_count,
        final_odom_error_m=odom_err,
        map_coverage_ratio=float(quality["coverage_ratio"]),
        planning_mode=planning_mode,
    )
