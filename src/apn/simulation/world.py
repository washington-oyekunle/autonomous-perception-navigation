"""Simple axis-aligned 2D world with static and moving obstacles."""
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
class DynamicObstacle:
    """A translating rectangular obstacle with bounded world reflection."""
    rectangle: Rectangle
    velocity_x: float
    velocity_y: float

    def advance(self, dt: float, width: float, height: float) -> None:
        if dt <= 0:
            raise ValueError("dt must be positive")
        box = self.rectangle
        x1, x2 = box.x_min + self.velocity_x * dt, box.x_max + self.velocity_x * dt
        y1, y2 = box.y_min + self.velocity_y * dt, box.y_max + self.velocity_y * dt
        if x1 < 0 or x2 > width:
            self.velocity_x *= -1
            x1, x2 = box.x_min + self.velocity_x * dt, box.x_max + self.velocity_x * dt
        if y1 < 0 or y2 > height:
            self.velocity_y *= -1
            y1, y2 = box.y_min + self.velocity_y * dt, box.y_max + self.velocity_y * dt
        self.rectangle = Rectangle(x1, y1, x2, y2)


@dataclass
class World2D:
    width: float
    height: float
    obstacles: list[Rectangle] = field(default_factory=list)
    dynamic_obstacles: list[DynamicObstacle] = field(default_factory=list)

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("World dimensions must be positive")

    @property
    def all_obstacles(self) -> tuple[Rectangle, ...]:
        return tuple(self.obstacles) + tuple(item.rectangle for item in self.dynamic_obstacles)

    def add_obstacle(self, obstacle: Rectangle) -> None:
        if obstacle.x_min < 0 or obstacle.y_min < 0:
            raise ValueError("Obstacles must lie inside the world")
        if obstacle.x_max > self.width or obstacle.y_max > self.height:
            raise ValueError("Obstacles must lie inside the world")
        self.obstacles.append(obstacle)

    def add_dynamic_obstacle(self, obstacle: DynamicObstacle) -> None:
        box = obstacle.rectangle
        if box.x_min < 0 or box.y_min < 0 or box.x_max > self.width or box.y_max > self.height:
            raise ValueError("Dynamic obstacle must start inside the world")
        self.dynamic_obstacles.append(obstacle)

    def step(self, dt: float) -> None:
        """Advance all moving obstacles by one simulation time step."""
        for obstacle in self.dynamic_obstacles:
            obstacle.advance(dt, self.width, self.height)

    def raycast(self, x: float, y: float, angle: float, max_range: float) -> float:
        """Return distance to nearest wall or obstacle, capped at max_range."""
        dx, dy = cos(angle), sin(angle)
        nearest = max_range
        if dx > 1e-12:
            nearest = min(nearest, (self.width - x) / dx)
        elif dx < -1e-12:
            nearest = min(nearest, (0.0 - x) / dx)
        if dy > 1e-12:
            nearest = min(nearest, (self.height - y) / dy)
        elif dy < -1e-12:
            nearest = min(nearest, (0.0 - y) / dy)

        for box in self.all_obstacles:
            if abs(dx) > 1e-12:
                tx1, tx2 = (box.x_min - x) / dx, (box.x_max - x) / dx
            elif box.x_min <= x <= box.x_max:
                tx1, tx2 = -inf, inf
            else:
                continue
            if abs(dy) > 1e-12:
                ty1, ty2 = (box.y_min - y) / dy, (box.y_max - y) / dy
            elif box.y_min <= y <= box.y_max:
                ty1, ty2 = -inf, inf
            else:
                continue
            t_enter = max(min(tx1, tx2), min(ty1, ty2))
            t_exit = min(max(tx1, tx2), max(ty1, ty2))
            if t_exit >= max(t_enter, 0.0):
                hit = t_enter if t_enter >= 0.0 else t_exit
                if 0.0 <= hit < nearest:
                    nearest = hit
        return max(0.0, min(max_range, nearest))
