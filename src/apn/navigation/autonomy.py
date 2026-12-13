"""Closed-loop navigation experiment for deterministic 2D scenarios.

The planner receives a conservative ground-truth occupancy map in this baseline.
The robot still collects LiDAR observations and builds its own online map. This
separates navigation-stack validation from SLAM/localization research.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import hypot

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

    def to_dict(self) -> dict[str, bool | int | float]:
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


def run_navigation(
    world: World2D,
    start: Pose2D,
    goal: tuple[float, float],
    *,
    resolution: float = 0.1,
    dt: float = 0.1,
    max_steps: int = 3000,
) -> NavigationMetrics:
    """Plan and execute a waypoint route; return reproducible run metrics."""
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
    controller = WaypointController(
        max_linear_speed=robot.max_linear_speed * 0.75,
        max_angular_speed=robot.max_angular_speed * 0.75,
        position_tolerance=resolution * 1.25,
    )
    lidar = Lidar2D(LidarConfig(num_rays=91, range_max=6.0))
    online_map = OccupancyGrid(truth.width, truth.height, resolution)
    previous = robot.pose
    distance_travelled = 0.0
    collisions = 0
    waypoint_index = 1 if len(waypoints) > 1 else 0
    success = False
    steps = 0

    for steps in range(1, max_steps + 1):
        scan = lidar.scan(world, robot.pose)
        online_map.integrate_scan(robot.pose, scan)
        while waypoint_index < len(waypoints) - 1:
            wx, wy = waypoints[waypoint_index]
            if hypot(wx - robot.pose.x, wy - robot.pose.y) > resolution * 1.8:
                break
            waypoint_index += 1

        command = controller.command(robot.pose, waypoints[waypoint_index])
        previous = robot.pose
        robot.step(command.linear, command.angular, dt, world)
        moved = hypot(robot.pose.x - previous.x, robot.pose.y - previous.y)
        distance_travelled += moved
        if command.linear > 0.05 and moved < 1e-10:
            collisions += 1

        if hypot(goal[0] - robot.pose.x, goal[1] - robot.pose.y) <= 0.25:
            success = True
            break

    goal_error = hypot(goal[0] - robot.pose.x, goal[1] - robot.pose.y)
    occupied = sum(
        online_map.is_occupied(row, col)
        for row in range(online_map.height)
        for col in range(online_map.width)
    )
    return NavigationMetrics(
        success=success,
        steps=steps,
        simulated_seconds=steps * dt,
        path_length_m=distance_travelled,
        final_goal_error_m=goal_error,
        collision_events=collisions,
        planned_cells=len(path),
        mapped_occupied_cells=occupied,
    )
