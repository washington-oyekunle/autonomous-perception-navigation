from apn.mapping.occupancy_grid import OccupancyGrid
from apn.models import LaserScan, Pose2D


def test_world_to_grid_and_bounds():
    grid = OccupancyGrid(10, 8, 0.5)
    assert grid.world_to_grid(0.1, 0.1) == (0, 0)
    assert grid.world_to_grid(5.0, 1.0) is None


def test_log_odds_scan_marks_free_and_occupied():
    grid = OccupancyGrid(20, 20, 0.5)
    scan = LaserScan((2.0,), 0.0, 0.1, 0.05, 5.0)
    grid.integrate_scan(Pose2D(1.0, 1.0, 0.0), scan)
    assert grid.cells[2][2] < 0
    assert grid.cells[2][5] < 0
    assert grid.cells[2][6] > 0
