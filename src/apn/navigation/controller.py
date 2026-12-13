"""A bounded proportional waypoint-following controller."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, sin

from apn.models import Pose2D


@dataclass(frozen=True, slots=True)
class VelocityCommand:
    linear: float
    angular: float


@dataclass
class WaypointController:
    linear_gain: float = 0.8
    angular_gain: float = 2.0
    max_linear_speed: float = 0.5
    max_angular_speed: float = 1.2
    position_tolerance: float = 0.15
    heading_slowdown_angle: float = 0.8

    def command(self, pose: Pose2D, target: tuple[float, float]) -> VelocityCommand:
        dx, dy = target[0] - pose.x, target[1] - pose.y
        distance = hypot(dx, dy)
        if distance <= self.position_tolerance:
            return VelocityCommand(0.0, 0.0)

        desired_yaw = atan2(dy, dx)
        heading_error = (desired_yaw - pose.yaw + 3.141592653589793) % (
            2 * 3.141592653589793
        ) - 3.141592653589793
        angular = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, self.angular_gain * heading_error),
        )
        alignment = max(0.0, cos(heading_error))
        linear = min(self.max_linear_speed, self.linear_gain * distance) * alignment
        if abs(heading_error) > self.heading_slowdown_angle:
            linear *= 0.25
        return VelocityCommand(linear, angular)
