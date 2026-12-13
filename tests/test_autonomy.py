from apn.navigation.autonomy import build_ground_truth_grid, run_navigation
from apn.simulation.scenarios import corridor_world


def test_ground_truth_grid_inflates_obstacles():
    world, _, _ = corridor_world()
    grid = build_ground_truth_grid(world, 0.1, 0.18)
    obstacle_cell = grid.world_to_grid(3.3, 2.0)
    nearby_cell = grid.world_to_grid(2.8, 2.0)
    assert obstacle_cell is not None and grid.is_occupied(*obstacle_cell)
    assert nearby_cell is not None and grid.is_occupied(*nearby_cell)


def test_closed_loop_navigation_reaches_goal():
    world, start, goal = corridor_world()
    metrics = run_navigation(world, start, goal, max_steps=3000)
    assert metrics.success
    assert metrics.final_goal_error_m <= 0.25
    assert metrics.path_length_m > 0
    assert metrics.mapped_occupied_cells > 0
