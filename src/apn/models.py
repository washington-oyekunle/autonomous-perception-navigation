"""Shared, dependency-light geometry and sensor data models."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin


@dataclass(frozen=True, slots=True)
class Pose2D:
    """Planar robot pose. Position is metres; yaw is radians."""

    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True, slots=True)
class Point2D:
    """A point in world coordinates, measured in metres."""

    x: float
    y: float


@dataclass(frozen=True, slots=True)
class LaserScan:
    """A planar range scan with evenly spaced angular samples."""

    ranges: tuple[float, ...]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    def angle_at(self, index: int) -> float:
        if not 0 <= index < len(self.ranges):
            raise IndexError(index)
        return self.angle_min + index * self.angle_increment

    def endpoint(self, pose: Pose2D, index: int) -> Point2D | None:
        distance = self.ranges[index]
        if distance >= self.range_max:
            return None
        angle = pose.yaw + self.angle_at(index)
        return Point2D(pose.x + distance * cos(angle), pose.y + distance * sin(angle))
