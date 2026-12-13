"""Quantitative occupancy-map and trajectory evaluation against simulator truth."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import hypot, sqrt

from apn.mapping.occupancy_grid import OccupancyGrid
from apn.models import LaserScan, Pose2D
from apn.simulation.world import World2D


@dataclass(frozen=True, slots=True)
class SlamMetrics:
    trajectory_rmse_m: float
    trajectory_max_error_m: float
    map_iou: float
    map_precision: float
    map_recall: float
    map_f1: float
    known_cell_ratio: float
    true_positive_cells: int
    false_positive_cells: int
    false_negative_cells: int

    def to_dict(self) -> dict[str, float | int]:
        return asdict(self)


def ground_truth_occupancy(world: World2D, resolution: float) -> OccupancyGrid:
    grid = OccupancyGrid(round(world.width / resolution), round(world.height / resolution), resolution)
    for row in range(grid.height):
        for col in range(grid.width):
            x = (col + 0.5) * resolution
            y = (row + 0.5) * resolution
            occupied = any(
                box.x_min <= x <= box.x_max and box.y_min <= y <= box.y_max
                for box in world.obstacles
            )
            grid.cells[row][col] = 5.0 if occupied else -5.0
    return grid


def evaluate_slam(
    world: World2D,
    estimated_poses: list[Pose2D],
    ground_truth_poses: list[Pose2D],
    scans: list[LaserScan],
    *,
    resolution: float = 0.1,
) -> tuple[OccupancyGrid, SlamMetrics]:
    """Build a map using estimated poses, then score map and trajectory.

    The caller must provide time-aligned pose and scan sequences of equal
    length. The evaluation map is integrated with estimated poses, never truth.
    """
    if not estimated_poses or len(estimated_poses) != len(ground_truth_poses) or len(scans) != len(estimated_poses):
        raise ValueError("Estimated poses, truth poses, and scans must have equal non-zero lengths")
    grid = OccupancyGrid(round(world.width / resolution), round(world.height / resolution), resolution)
    for pose, scan in zip(estimated_poses, scans):
        grid.integrate_scan(pose, scan)

    errors = [hypot(a.x-b.x, a.y-b.y) for a, b in zip(estimated_poses, ground_truth_poses)]
    rmse = sqrt(sum(error*error for error in errors) / len(errors))
    truth = ground_truth_occupancy(world, resolution)
    tp = fp = fn = known = 0
    for row in range(grid.height):
        for col in range(grid.width):
            predicted_known = abs(grid.cells[row][col]) > 0.1
            known += int(predicted_known)
            predicted = grid.is_occupied(row, col)
            actual = truth.is_occupied(row, col)
            tp += int(predicted and actual)
            fp += int(predicted and not actual)
            fn += int(not predicted and actual and predicted_known)
    precision = tp / (tp + fp) if tp + fp else 0.0
    recall = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2*precision*recall/(precision+recall) if precision+recall else 0.0
    union = tp + fp + fn
    metrics = SlamMetrics(
        trajectory_rmse_m=rmse,
        trajectory_max_error_m=max(errors),
        map_iou=tp / union if union else 0.0,
        map_precision=precision,
        map_recall=recall,
        map_f1=f1,
        known_cell_ratio=known / (grid.width * grid.height),
        true_positive_cells=tp,
        false_positive_cells=fp,
        false_negative_cells=fn,
    )
    return grid, metrics
