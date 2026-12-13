"""End-to-end 2-D LiDAR odometry, scan matching, and loop-closure pipeline."""
from __future__ import annotations
from dataclasses import dataclass
from apn.models import LaserScan, Pose2D
from apn.slam.pose_graph import LoopClosureDetector, PoseGraph, relative_pose, compose
from apn.slam.scan_matching import ICPScanMatcher, scan_points

@dataclass(frozen=True, slots=True)
class SlamFrame:
    index: int
    pose: Pose2D
    matched: bool
    loop_closure_added: bool
    fitness: float

class LidarSlam2D:
    """Keyframe-based 2-D SLAM using ICP and an anchor-fixed pose graph."""
    def __init__(self, matcher=None, loop_detector=None, keyframe_distance: float = 0.35):
        self.matcher = matcher or ICPScanMatcher()
        self.loop_detector = loop_detector or LoopClosureDetector()
        self.keyframe_distance = keyframe_distance
        self.graph = PoseGraph()
        self.scans: list[LaserScan] = []
        self.frames: list[SlamFrame] = []

    @staticmethod
    def _world_points(scan: LaserScan, pose: Pose2D):
        return scan_points(scan, pose, stride=2)

    def add_scan(self, scan: LaserScan, odometry_pose: Pose2D) -> SlamFrame:
        index = len(self.scans)
        if index == 0:
            self.graph.add_pose(odometry_pose)
            self.scans.append(scan)
            self._last_odom = odometry_pose
            frame = SlamFrame(index, odometry_pose, True, False, 0.0)
            self.frames.append(frame)
            return frame
        previous = self.graph.poses[-1]
        initial = compose(previous, relative_pose(self._last_odom, odometry_pose))
        result = self.matcher.match(scan, initial, self._world_points(self.scans[-1], previous))
        estimate = result.pose if result.converged else initial
        node = self.graph.add_pose(estimate)
        self.graph.add_constraint(index-1, node, relative_pose(previous, estimate), 1.0)
        loop_added = False
        for candidate in self.loop_detector.candidates(self.graph.poses, node):
            candidate_pose = self.graph.poses[candidate]
            loop = self.matcher.match(scan, estimate, self._world_points(self.scans[candidate], candidate_pose))
            if loop.converged and loop.mean_error <= self.loop_detector.max_match_error:
                self.graph.add_constraint(candidate, node, relative_pose(candidate_pose, loop.pose), 4.0, True)
                loop_added = True
                break
        self.scans.append(scan)
        self._last_odom = odometry_pose
        if loop_added:
            self.graph.optimize()
            estimate = self.graph.poses[node]
        frame = SlamFrame(index, estimate, result.converged, loop_added, result.mean_error)
        self.frames.append(frame)
        return frame

    def reset(self) -> None:
        self.graph = PoseGraph()
        self.scans.clear()
        self.frames.clear()
        if hasattr(self, "_last_odom"):
            del self._last_odom
