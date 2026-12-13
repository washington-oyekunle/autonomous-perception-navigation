"""Idealized 2D LiDAR sensor for the simulator."""

from __future__ import annotations

from dataclasses import dataclass
from math import pi

from apn.models import LaserScan, Pose2D
from apn.simulation.world import World2D


@dataclass(frozen=True, slots=True)
class LidarConfig:
    num_rays: int = 180
    field_of_view: float = 2.0 * pi
    range_min: float = 0.05
    range_max: float = 8.0

    def __post_init__(self) -> None:
        if self.num_rays < 2:
            raise ValueError("num_rays must be at least 2")
        if not 0 < self.field_of_view <= 2 * pi:
            raise ValueError("field_of_view must be in (0, 2*pi]")
        if self.range_min < 0 or self.range_max <= self.range_min:
            raise ValueError("Invalid LiDAR range limits")


class Lidar2D:
    def __init__(self, config: LidarConfig | None = None) -> None:
        self.config = config or LidarConfig()

    def scan(self, world: World2D, pose: Pose2D) -> LaserScan:
        cfg = self.config
        increment = cfg.field_of_view / (cfg.num_rays - 1)
        angle_min = -cfg.field_of_view / 2
        ranges = tuple(
            max(
                cfg.range_min,
                world.raycast(
                    pose.x,
                    pose.y,
                    pose.yaw + angle_min + i * increment,
                    cfg.range_max,
                ),
            )
            for i in range(cfg.num_rays)
        )
        return LaserScan(ranges, angle_min, increment, cfg.range_min, cfg.range_max)
