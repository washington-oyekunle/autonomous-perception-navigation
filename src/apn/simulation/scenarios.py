"""Deterministic benchmark worlds for navigation experiments."""
from apn.models import Pose2D
from apn.simulation.world import Rectangle, World2D


def corridor_world() -> tuple[World2D, Pose2D, tuple[float, float]]:
    """A wall-and-gap scenario that requires a non-straight route."""
    world = World2D(12.0, 8.0)
    world.add_obstacle(Rectangle(3.0, 0.0, 3.7, 5.4))
    world.add_obstacle(Rectangle(6.0, 2.6, 6.7, 8.0))
    world.add_obstacle(Rectangle(9.0, 0.0, 9.7, 5.2))
    return world, Pose2D(1.0, 1.0, 0.0), (11.0, 7.0)
