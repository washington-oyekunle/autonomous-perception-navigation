from apn.models import Pose2D
from apn.simulation.lidar import Lidar2D, LidarConfig
from apn.simulation.world import Rectangle, World2D
from apn.slam.evaluation import evaluate_slam


def test_slam_evaluation_returns_finite_metrics():
    world = World2D(5, 5)
    world.add_obstacle(Rectangle(3, 2, 3.5, 3))
    pose = Pose2D(1, 1, 0)
    scan = Lidar2D(LidarConfig(num_rays=61, range_max=4)).scan(world, pose)
    _, metrics = evaluate_slam(world, [pose], [pose], [scan], resolution=0.1)
    assert metrics.trajectory_rmse_m == 0
    assert 0 <= metrics.map_iou <= 1
    assert metrics.known_cell_ratio > 0
