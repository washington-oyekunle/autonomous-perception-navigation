"""Integrated dynamic-obstacle navigation and recovery simulation."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import hypot

from apn.models import Pose2D
from apn.navigation.controller import WaypointController
from apn.navigation.obstacle_avoidance import LidarObstacleAvoider
from apn.navigation.recovery import RecoveryBehavior
from apn.planning.astar import astar, grid_path_to_world
from apn.navigation.autonomy import build_ground_truth_grid
from apn.simulation.lidar import Lidar2D, LidarConfig
from apn.simulation.robot import DifferentialDriveRobot
from apn.simulation.world import World2D


@dataclass(frozen=True, slots=True)
class DynamicRunMetrics:
    success: bool
    steps: int
    travelled_m: float
    recovery_attempts: int
    blocked_steps: int
    final_goal_error_m: float

    def to_dict(self):
        return asdict(self)


def run_dynamic_navigation(world: World2D, start: Pose2D, goal: tuple[float, float],
                           *, dt: float = 0.1, max_steps: int = 2500) -> DynamicRunMetrics:
    """Run a static global route with dynamic LiDAR avoidance and recovery."""
    robot = DifferentialDriveRobot(start)
    grid = build_ground_truth_grid(world, 0.1, robot.radius)
    start_cell, goal_cell = grid.world_to_grid(start.x, start.y), grid.world_to_grid(*goal)
    if start_cell is None or goal_cell is None:
        raise ValueError("Start and goal must be inside the world")
    path = astar(grid, start_cell, goal_cell)
    if not path:
        raise RuntimeError("No initial global path exists")
    waypoints = grid_path_to_world(path, grid)
    controller = WaypointController(max_linear_speed=0.35, position_tolerance=0.14)
    lidar = Lidar2D(LidarConfig(num_rays=91, range_max=5.0))
    avoider = LidarObstacleAvoider()
    recovery = RecoveryBehavior()
    index = min(1, len(waypoints) - 1)
    distance = 0.0
    blocked = 0
    success = False
    steps = 0

    for steps in range(1, max_steps + 1):
        world.step(dt)
        scan = lidar.scan(world, robot.pose)
        while index < len(waypoints) - 1 and hypot(
            waypoints[index][0] - robot.pose.x, waypoints[index][1] - robot.pose.y
        ) < 0.2:
            index += 1
        desired_command = controller.command(robot.pose, waypoints[index])
        command = avoider.filter(desired_command, scan)
        override = recovery.command()
        if override is not None:
            command = override
        old = robot.pose
        robot.step(command.linear, command.angular, dt, world)
        moved = hypot(robot.pose.x - old.x, robot.pose.y - old.y)
        distance += moved
        if command.linear > 0.05 and moved < 1e-5:
            blocked += 1
        recovery.observe(commanded_forward=desired_command.linear > 0.05, moved_distance=moved)
        if hypot(goal[0] - robot.pose.x, goal[1] - robot.pose.y) <= 0.25:
            success = True
            break

    return DynamicRunMetrics(
        success, steps, distance, recovery.attempts, blocked,
        hypot(goal[0] - robot.pose.x, goal[1] - robot.pose.y),
    )
