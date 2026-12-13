from apn.models import Pose2D
from apn.simulation.lidar import Lidar2D, LidarConfig
from apn.simulation.robot import DifferentialDriveRobot
from apn.simulation.world import DynamicObstacle, Rectangle, World2D


def test_dynamic_obstacle_moves_and_changes_lidar_return():
    world = World2D(10, 6)
    world.add_dynamic_obstacle(DynamicObstacle(Rectangle(4, 2, 4.5, 3), -1.0, 0.0))
    lidar = Lidar2D(LidarConfig(num_rays=3, field_of_view=0.2, range_max=8))
    pose = Pose2D(1, 2.5, 0)
    before = lidar.scan(world, pose).ranges[1]
    world.step(1.0)
    after = lidar.scan(world, pose).ranges[1]
    assert after < before


def test_robot_collision_checks_dynamic_obstacles():
    world = World2D(8, 5)
    world.add_dynamic_obstacle(DynamicObstacle(Rectangle(2, 1, 2.5, 2), 0, 0))
    robot = DifferentialDriveRobot(Pose2D(1.5, 1.5, 0), radius=0.2)
    old = robot.pose
    robot.step(0.8, 0, 1, world)
    assert robot.pose == old
