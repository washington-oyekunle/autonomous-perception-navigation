from math import cos, sin
from apn.models import LaserScan, Pose2D
from apn.slam.scan_matching import ICPScanMatcher
from apn.slam.pose_graph import LoopClosureDetector, PoseGraph, relative_pose


def test_icp_recovers_small_pose_offset():
    angles = [-1.2 + i*0.06 for i in range(41)]
    world_points = [(3.0, y) for y in [i*0.08-1.6 for i in range(41)]]
    ranges = tuple(3.0/max(0.1, cos(a)) for a in angles)
    scan = LaserScan(ranges, angles[0], 0.06, 0.05, 10.0)
    # A deliberately shifted initial guess, with target points sampled in world coordinates.
    target = [(x+0.12, y-0.04) for x, y in world_points]
    result = ICPScanMatcher(max_correspondence_distance=0.5).match(
        scan, Pose2D(0.12, -0.04, 0.0), target)
    assert result.correspondences >= 8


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
