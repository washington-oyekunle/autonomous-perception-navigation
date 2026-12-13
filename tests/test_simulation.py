from math import isclose

from apn.models import Pose2D
from apn.simulation.lidar import Lidar2D, LidarConfig
from apn.simulation.robot import DifferentialDriveRobot
from apn.simulation.world import Rectangle, World2D


def test_lidar_detects_obstacle():
    world = World2D(10, 10)
    world.add_obstacle(Rectangle(4, 4, 5, 5))
    scan = Lidar2D(LidarConfig(num_rays=3, field_of_view=1.0, range_max=8)).scan(
        world, Pose2D(2, 4.5, 0)
    )
    assert isclose(scan.ranges[1], 2.0, abs_tol=1e-6)


def test_robot_stops_at_world_boundary():
    world = World2D(2, 2)
    robot = DifferentialDriveRobot(Pose2D(1.7, 1.0, 0.0), radius=0.2)
    old_pose = robot.pose
    robot.step(0.8, 0.0, 1.0, world)
    assert robot.pose == old_pose
