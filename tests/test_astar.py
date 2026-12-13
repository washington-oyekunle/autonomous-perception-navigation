from apn.mapping.occupancy_grid import OccupancyGrid
from apn.planning.astar import astar


def test_astar_finds_path_through_known_free_cells():
    grid = OccupancyGrid(10, 10, 1.0)
    for row in range(10):
        for col in range(10):
            grid.cells[row][col] = -1.0
    path = astar(grid, (0, 0), (9, 9))
    assert path is not None
    assert path[0] == (0, 0)
    assert path[-1] == (9, 9)


def test_astar_rejects_unknown_cells_by_default():
    grid = OccupancyGrid(5, 5, 1.0)
    assert astar(grid, (0, 0), (4, 4)) is None


def test_astar_does_not_cut_diagonal_corners():
    grid = OccupancyGrid(3, 3, 1.0)
    for row in range(3):
        for col in range(3):
            grid.cells[row][col] = -1.0
    grid.cells[0][1] = 2.0
    grid.cells[1][0] = 2.0
    assert astar(grid, (0, 0), (1, 1)) is None
