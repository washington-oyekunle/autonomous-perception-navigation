"""A small log-odds occupancy grid for 2D range-sensor mapping."""

from __future__ import annotations

from dataclasses import dataclass, field
from math import floor, log

from apn.models import LaserScan, Pose2D


@dataclass
class OccupancyGrid:
    """Grid map with log-odds updates.

    Grid origin is the lower-left world-coordinate corner. Data is indexed [row, col].
    Positive log odds indicate occupied space; negative values indicate free space.
    """

    width: int
    height: int
    resolution: float
    origin_x: float = 0.0
    origin_y: float = 0.0
    occupied_threshold: float = 0.65
    free_log_odds: float = -0.4
    occupied_log_odds: float = 0.85
    min_log_odds: float = -5.0
    max_log_odds: float = 5.0
    cells: list[list[float]] = field(init=False)

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or self.resolution <= 0:
            raise ValueError("Grid dimensions and resolution must be positive")
        if not 0.0 < self.occupied_threshold < 1.0:
            raise ValueError("occupied_threshold must be between zero and one")
        self.cells = [[0.0 for _ in range(self.width)] for _ in range(self.height)]

    @property
    def occupied_logit_threshold(self) -> float:
        return log(self.occupied_threshold / (1.0 - self.occupied_threshold))

    def world_to_grid(self, x: float, y: float) -> tuple[int, int] | None:
        col = floor((x - self.origin_x) / self.resolution)
        row = floor((y - self.origin_y) / self.resolution)
        if 0 <= row < self.height and 0 <= col < self.width:
            return row, col
        return None

    def probability(self, row: int, col: int) -> float:
        from math import exp

        value = self.cells[row][col]
        return 1.0 / (1.0 + exp(-value))

    def is_occupied(self, row: int, col: int) -> bool:
        return self.cells[row][col] >= self.occupied_logit_threshold

    def update_cell(self, row: int, col: int, log_odds_delta: float) -> None:
        if 0 <= row < self.height and 0 <= col < self.width:
            self.cells[row][col] = max(
                self.min_log_odds,
                min(self.max_log_odds, self.cells[row][col] + log_odds_delta),
            )

    @staticmethod
    def _bresenham(start: tuple[int, int], end: tuple[int, int]) -> list[tuple[int, int]]:
        """Return integer grid cells along a line, including both endpoints."""
        y0, x0 = start
        y1, x1 = end
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        error = dx - dy
        points: list[tuple[int, int]] = []
        while True:
            points.append((y0, x0))
            if x0 == x1 and y0 == y1:
                break
            twice = 2 * error
            if twice > -dy:
                error -= dy
                x0 += sx
            if twice < dx:
                error += dx
                y0 += sy
        return points

    def integrate_scan(self, pose: Pose2D, scan: LaserScan) -> None:
        """Mark traversed ray cells free and measured endpoints occupied."""
        origin = self.world_to_grid(pose.x, pose.y)
        if origin is None:
            return
        for index, distance in enumerate(scan.ranges):
            angle = pose.yaw + scan.angle_at(index)
            measured = min(distance, scan.range_max)
            end_x = pose.x + measured * __import__("math").cos(angle)
            end_y = pose.y + measured * __import__("math").sin(angle)
            endpoint = self.world_to_grid(end_x, end_y)
            if endpoint is None:
                continue
            ray = self._bresenham(origin, endpoint)
            hit = distance < scan.range_max
            free_cells = ray[:-1] if hit else ray
            for row, col in free_cells:
                self.update_cell(row, col, self.free_log_odds)
            if hit:
                row, col = endpoint
                self.update_cell(row, col, self.occupied_log_odds)

    def to_ascii(self, unknown: str = " ", free: str = ".", occupied: str = "#") -> str:
        """Render the grid from top row to bottom row for terminal inspection."""
        rows = []
        for row in reversed(self.cells):
            chars = []
            for value in row:
                if value >= self.occupied_logit_threshold:
                    chars.append(occupied)
                elif value < -0.1:
                    chars.append(free)
                else:
                    chars.append(unknown)
            rows.append("".join(chars))
        return "\n".join(rows)
