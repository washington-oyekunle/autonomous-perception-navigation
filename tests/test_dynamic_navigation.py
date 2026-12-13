from apn.models import Pose2D
from apn.navigation.dynamic_simulation import run_dynamic_navigation
from apn.simulation.world import DynamicObstacle, Rectangle, World2D


def test_dynamic_navigation_runs_with_moving_obstacle():
    world = World2D(8, 6)
    world.add_dynamic_obstacle(DynamicObstacle(Rectangle(3, 2, 3.4, 2.8), 0, 0.25))
    result = run_dynamic_navigation(world, Pose2D(1, 1, 0), (7, 1), max_steps=500)
    assert result.steps > 0
    assert result.travelled_m >= 0
    assert result.final_goal_error_m >= 0
