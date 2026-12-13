from math import cos, hypot, pi, sin

from apn.models import LaserScan, Pose2D
from apn.slam.pose_graph import LoopClosureDetector, PoseGraph
from apn.slam.scan_matching import ICPScanMatcher


def test_icp_recovers_small_pose_offset():
    count = 120
    angle_min = -pi
    increment = 2 * pi / count
    ranges = tuple(
        3.0 + 0.35 * sin(3 * (angle_min + i * increment))
        + 0.2 * cos(5 * (angle_min + i * increment))
        for i in range(count)
    )
    scan = LaserScan(ranges, angle_min, increment, 0.05, 10.0)
    truth = Pose2D(0.25, -0.12, 0.08)
    target = [
        (
            truth.x + r * cos(angle_min + i * increment + truth.yaw),
            truth.y + r * sin(angle_min + i * increment + truth.yaw),
        )
        for i, r in enumerate(ranges)
    ]
    initial = Pose2D(0.23, -0.11, 0.07)
    result = ICPScanMatcher(max_correspondence_distance=0.8).match(
        scan, initial, target
    )
    assert result.converged
    assert result.correspondences >= 8
    assert hypot(result.pose.x - truth.x, result.pose.y - truth.y) < 0.01
    assert abs(result.pose.yaw - truth.yaw) < 0.01


def test_icp_rejects_insufficient_geometry():
    scan = LaserScan((1.0, 1.0, 1.0), -0.5, 0.5, 0.05, 10.0)
    result = ICPScanMatcher().match(scan, Pose2D(0.0, 0.0), [])
    assert not result.converged
    assert result.correspondences == 0


def test_pose_graph_loop_constraint_reduces_drift():
    graph = PoseGraph()
    a = graph.add_pose(Pose2D(0, 0, 0))
    b = graph.add_pose(Pose2D(1.2, 0, 0))
    c = graph.add_pose(Pose2D(2.4, 0, 0))
    graph.add_constraint(a, b, Pose2D(1, 0, 0), 1.0)
    graph.add_constraint(b, c, Pose2D(1, 0, 0), 1.0)
    graph.add_constraint(a, c, Pose2D(2, 0, 0), 3.0, True)
    before = graph.total_error()
    after = graph.optimize()
    assert after < before


def test_loop_candidates_skip_recent_poses():
    poses = [Pose2D(float(i), 0, 0) for i in range(30)]
    poses.append(Pose2D(0.1, 0, 0))
    assert 0 in LoopClosureDetector(min_separation=20).candidates(poses, 30)


def test_icp_iteration_limit_is_not_reported_as_convergence():
    count = 120
    angle_min = -pi
    increment = 2 * pi / count
    ranges = tuple(
        3.0 + 0.35 * sin(3 * (angle_min + i * increment))
        + 0.2 * cos(5 * (angle_min + i * increment))
        for i in range(count)
    )
    scan = LaserScan(ranges, angle_min, increment, 0.05, 10.0)
    matcher = ICPScanMatcher(max_iterations=1)
    result = matcher.match(scan, Pose2D(0.25, -0.12, 0.08), [
        (
            0.25 + r * cos(angle_min + i * increment + 0.08),
            -0.12 + r * sin(angle_min + i * increment + 0.08),
        )
        for i, r in enumerate(ranges)
    ])
    assert not result.converged
    assert result.iterations == 1
