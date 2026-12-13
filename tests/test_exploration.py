from apn.mapping.occupancy_grid import OccupancyGrid
from apn.planning.exploration import detect_frontiers, select_frontier_goal


def test_frontiers_are_unknown_cells_touching_known_free_space():
    grid = OccupancyGrid(8, 8, 1.0)
    grid.update_cell(3, 3, -1.0)
    frontiers = detect_frontiers(grid)
    assert (3, 4) in frontiers
    assert (4, 4) in frontiers
    assert (7, 7) not in frontiers


def test_frontier_goal_is_reachable_known_free_cell():
    grid = OccupancyGrid(8, 8, 1.0)
    for row in range(2, 6):
        for col in range(2, 5):
            grid.update_cell(row, col, -1.0)
    goal = select_frontier_goal(grid, (3, 3))
    assert goal is not None
    assert grid.is_free(*goal)


def test_frontier_returns_none_when_no_known_free_area():
    grid = OccupancyGrid(5, 5, 1.0)
    assert detect_frontiers(grid) == []
    assert select_frontier_goal(grid, (2, 2)) is None
