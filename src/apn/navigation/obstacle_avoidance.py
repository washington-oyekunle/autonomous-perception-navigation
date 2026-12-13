"""Reactive LiDAR obstacle avoidance layer for dynamic environments."""
from __future__ import annotations

from dataclasses import dataclass

from apn.models import LaserScan
from apn.navigation.controller import VelocityCommand


@dataclass(frozen=True, slots=True)
class AvoidanceConfig:
    stop_distance: float = 0.65
    caution_distance: float = 1.2
    front_half_angle: float = 0.45

    def __post_init__(self) -> None:
        if not 0 < self.stop_distance < self.caution_distance:
            raise ValueError("Require 0 < stop_distance < caution_distance")


class LidarObstacleAvoider:
    """Slow near obstacles and turn toward the clearer side when blocked."""

    def __init__(self, config: AvoidanceConfig | None = None) -> None:
        self.config = config or AvoidanceConfig()

    def filter(self, command: VelocityCommand, scan: LaserScan) -> VelocityCommand:
        front, left, right = [], [], []
        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_at(index)
            if abs(angle) <= self.config.front_half_angle:
                front.append(distance)
            elif 0 < angle < 1.2:
                left.append(distance)
            elif -1.2 < angle < 0:
                right.append(distance)
        nearest = min(front, default=scan.range_max)
        if nearest <= self.config.stop_distance:
            left_clearance = sum(left) / len(left) if left else 0.0
            right_clearance = sum(right) / len(right) if right else 0.0
            turn = 0.8 if left_clearance >= right_clearance else -0.8
            return VelocityCommand(0.0, turn)
        if nearest < self.config.caution_distance:
            scale = (nearest - self.config.stop_distance) / (
                self.config.caution_distance - self.config.stop_distance
            )
            return VelocityCommand(command.linear * max(0.0, min(1.0, scale)), command.angular)
        return command
