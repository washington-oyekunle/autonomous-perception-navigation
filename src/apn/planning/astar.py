"""8-connected A* planner for occupancy grids."""

from __future__ import annotations

from heapq import heappop, heappush
from math import hypot

from apn.mapping.occupancy_grid import OccupancyGrid


_NEIGHBORS = (
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, 1.41421356237), (-1, 1, 1.41421356237),
    (1, -1, 1.41421356237), (1, 1, 1.41421356237),
)


def astar(
    grid: OccupancyGrid,
    start: tuple[int, int],
    goal: tuple[int, int],
    *,
    allow_unknown: bool = False,
) -> list[tuple[int, int]] | None:
    """Find a path in (row, col) coordinates; return None when no path exists.

    Unknown cells are blocked by default. Diagonal moves cannot cut across occupied
    corners. The returned path includes both start and goal.
    """
    for label, (row, col) in (("start", start), ("goal", goal)):
        if not (0 <= row < grid.height and 0 <= col < grid.width):
            raise ValueError(f"{label} lies outside the map")
        if grid.is_occupied(row, col):
            raise ValueError(f"{label} is occupied")

    def traversable(row: int, col: int) -> bool:
        if not (0 <= row < grid.height and 0 <= col < grid.width):
            return False
        value = grid.cells[row][col]
        if grid.is_occupied(row, col):
            return False
        return allow_unknown or value < -0.1

    frontier: list[tuple[float, float, tuple[int, int]]] = []
    heappush(frontier, (0.0, 0.0, start))
    came_from: dict[tuple[int, int], tuple[int, int] | None] = {start: None}
    cost_so_far = {start: 0.0}

    while frontier:
        _, cost, current = heappop(frontier)
        if cost > cost_so_far.get(current, float("inf")):
            continue
        if current == goal:
            path = []
            node: tuple[int, int] | None = goal
            while node is not None:
                path.append(node)
                node = came_from[node]
            return list(reversed(path))

        row, col = current
        for dr, dc, step_cost in _NEIGHBORS:
            nxt = (row + dr, col + dc)
            if not traversable(*nxt):
                continue
            if dr and dc:
                if not traversable(row + dr, col) or not traversable(row, col + dc):
                    continue
            new_cost = cost + step_cost
            if new_cost >= cost_so_far.get(nxt, float("inf")):
                continue
            cost_so_far[nxt] = new_cost
            came_from[nxt] = current
            heuristic = hypot(goal[0] - nxt[0], goal[1] - nxt[1])
            heappush(frontier, (new_cost + heuristic, new_cost, nxt))
    return None


def grid_path_to_world(
    path: list[tuple[int, int]], grid: OccupancyGrid
) -> list[tuple[float, float]]:
    """Convert grid cells to world-coordinate cell centers."""
    return [
        (
            grid.origin_x + (col + 0.5) * grid.resolution,
            grid.origin_y + (row + 0.5) * grid.resolution,
        )
        for row, col in path
    ]
