"""Simple axis-aligned 2D world with ray casting."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import cos, inf, sin


@dataclass(frozen=True, slots=True)
class Rectangle:
    x_min: float
    y_min: float
    x_max: float
    y_max: float

    def __post_init__(self) -> None:
        if self.x_min >= self.x_max or self.y_min >= self.y_max:
            raise ValueError("Rectangle bounds must have positive area")


@dataclass
class World2D:
    width: float
    height: float
    obstacles: list[Rectangle] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("World dimensions must be positive")

    def add_obstacle(self, obstacle: Rectangle) -> None:
        if obstacle.x_min < 0 or obstacle.y_min < 0:
            raise ValueError("Obstacles must lie inside the world")
        if obstacle.x_max > self.width or obstacle.y_max > self.height:
            raise ValueError("Obstacles must lie inside the world")
        self.obstacles.append(obstacle)

    def raycast(self, x: float, y: float, angle: float, max_range: float) -> float:
        """Return distance to nearest wall/obstacle, capped at max_range."""
        dx, dy = cos(angle), sin(angle)
        nearest = max_range

        # World boundary intersections.
        if dx > 1e-12:
            nearest = min(nearest, (self.width - x) / dx)
        elif dx < -1e-12:
            nearest = min(nearest, (0.0 - x) / dx)
        if dy > 1e-12:
            nearest = min(nearest, (self.height - y) / dy)
        elif dy < -1e-12:
            nearest = min(nearest, (0.0 - y) / dy)

        # Slab intersection with each axis-aligned rectangle.
        for box in self.obstacles:
            tx1 = (box.x_min - x) / dx if abs(dx) > 1e-12 else (-inf if box.x_min <= x <= box.x_max else inf)
            tx2 = (box.x_max - x) / dx if abs(dx) > 1e-12 else (inf if box.x_min <= x <= box.x_max else inf)
            ty1 = (box.y_min - y) / dy if abs(dy) > 1e-12 else (-inf if box.y_min <= y <= box.y_max else inf)
            ty2 = (box.y_max - y) / dy if abs(dy) > 1e-12 else (inf if box.y_min <= y <= box.y_max else inf)
            t_enter = max(min(tx1, tx2), min(ty1, ty2))
            t_exit = min(max(tx1, tx2), max(ty1, ty2))
            if t_exit >= max(t_enter, 0.0):
                hit = t_enter if t_enter >= 0.0 else t_exit
                if 0.0 <= hit < nearest:
                    nearest = hit
        return max(0.0, min(max_range, nearest))
