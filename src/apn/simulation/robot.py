"""Differential-drive robot kinematics and collision checks."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, sin

from apn.models import Pose2D
from apn.simulation.world import World2D


@dataclass
class DifferentialDriveRobot:
    pose: Pose2D
    wheel_base: float = 0.32
    radius: float = 0.18
    max_linear_speed: float = 0.8
    max_angular_speed: float = 1.8

    def __post_init__(self) -> None:
        if min(self.wheel_base, self.radius, self.max_linear_speed, self.max_angular_speed) <= 0:
            raise ValueError("Robot dimensions and speed limits must be positive")

    def step(self, linear: float, angular: float, dt: float, world: World2D) -> Pose2D:
        if dt <= 0:
            raise ValueError("dt must be positive")
        v = max(-self.max_linear_speed, min(self.max_linear_speed, linear))
        w = max(-self.max_angular_speed, min(self.max_angular_speed, angular))
        # Sample intermediate poses to approximate swept-footprint collision.
        samples = 3 if abs(v) * dt > self.radius * 0.4 else 1
        current = self.pose
        for i in range(1, samples + 1):
            frac = i / samples
            step_dt = dt * frac
            mid_yaw = self.pose.yaw + 0.5 * w * step_dt
            candidate = Pose2D(
                self.pose.x + v * cos(mid_yaw) * step_dt,
                self.pose.y + v * sin(mid_yaw) * step_dt,
                (self.pose.yaw + w * step_dt + pi) % (2 * pi) - pi,
            )
            if self._collides(candidate, world):
                return self.pose
            current = candidate
        self.pose = current
        return self.pose

    def _collides(self, pose: Pose2D, world: World2D) -> bool:
        if (
            pose.x - self.radius < 0
            or pose.y - self.radius < 0
            or pose.x + self.radius > world.width
            or pose.y + self.radius > world.height
        ):
            return True
        for box in world.all_obstacles:
            closest_x = max(box.x_min, min(pose.x, box.x_max))
            closest_y = max(box.y_min, min(pose.y, box.y_max))
            if (pose.x - closest_x) ** 2 + (pose.y - closest_y) ** 2 < self.radius**2:
                return True
        return False
