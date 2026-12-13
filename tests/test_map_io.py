"""Occupancy-grid serialization and quality metrics."""
from __future__ import annotations

from apn.mapping.occupancy_grid import OccupancyGrid
from apn.models import LaserScan, Pose2D


def test_quality_metrics_and_roundtrip() -> None:
    grid = OccupancyGrid(width=20, height=10, resolution=0.2)
    grid.cells[2][3] = 5.0
    grid.cells[5][5] = -3.0
    metrics = grid.quality_metrics()
    assert metrics["occupied_cells"] == 1
    assert metrics["free_cells"] == 1
    assert metrics["unknown_cells"] == 198
    assert abs(metrics["coverage_ratio"] - 2 / 200) < 1e-12

    data = grid.to_dict()
    restored = OccupancyGrid.from_dict(data)
    assert restored.width == grid.width
    assert restored.height == grid.height
    assert restored.cells[2][3] == 5.0
    assert restored.cells[5][5] == -3.0
    assert restored.is_occupied(2, 3)
    assert restored.is_free(5, 5)
    assert restored.is_unknown(0, 0)


def test_integrate_then_serialize() -> None:
    grid = OccupancyGrid(width=40, height=40, resolution=0.25)
    pose = Pose2D(5.0, 5.0, 0.0)
    scan = LaserScan(
        ranges=(1.0,) * 5,
        angle_min=-0.4,
        angle_increment=0.2,
        range_min=0.05,
        range_max=8.0,
    )
    grid.integrate_scan(pose, scan)
    data = grid.to_dict()
    restored = OccupancyGrid.from_dict(data)
    assert restored.quality_metrics()["occupied_cells"] == grid.quality_metrics()["occupied_cells"]
