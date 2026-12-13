"""Frontier detection and reachable-goal selection for autonomous exploration."""

from __future__ import annotations

from math import hypot

from apn.mapping.occupancy_grid import OccupancyGrid
from apn.planning.astar import astar


def detect_frontiers(grid: OccupancyGrid) -> list[tuple[int, int]]:
    """Return unknown cells adjacent (8-connected) to at least one known-free cell."""
    frontiers: list[tuple[int, int]] = []
    for row in range(grid.height):
        for col in range(grid.width):
            if not grid.is_unknown(row, col):
                continue
            adjacent_free = any(
                0 <= row + dr < grid.height
                and 0 <= col + dc < grid.width
                and grid.is_free(row + dr, col + dc)
                for dr in (-1, 0, 1)
                for dc in (-1, 0, 1)
                if dr or dc
            )
            if adjacent_free:
                frontiers.append((row, col))
    return frontiers


def select_frontier_goal(
    grid: OccupancyGrid, start: tuple[int, int]
) -> tuple[int, int] | None:
    """Choose the nearest reachable free cell adjacent to an unknown frontier.

    The returned goal is always known-free, so the existing A* planner can route
    to it without traversing unknown space.
    """
    frontiers = set(detect_frontiers(grid))
    candidates: set[tuple[int, int]] = set()
    for row, col in frontiers:
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            cell = (row + dr, col + dc)
            if (
                0 <= cell[0] < grid.height
                and 0 <= cell[1] < grid.width
                and grid.is_free(*cell)
            ):
                candidates.add(cell)

    ranked = sorted(candidates, key=lambda cell: hypot(cell[0] - start[0], cell[1] - start[1]))
    for goal in ranked:
        if astar(grid, start, goal) is not None:
            return goal
    return None
