"""Dependency-free 2-D point-to-point ICP scan matching."""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, sin
from statistics import mean

from apn.models import LaserScan, Pose2D


@dataclass(frozen=True, slots=True)
class ScanMatchResult:
    pose: Pose2D
    converged: bool
    iterations: int
    correspondences: int
    mean_error: float


def scan_points(scan: LaserScan, pose: Pose2D | None = None, stride: int = 1) -> list[tuple[float, float]]:
    """Convert valid returns into Cartesian points in the scan or world frame."""
    if stride < 1:
        raise ValueError("stride must be positive")
    points = []
    for i in range(0, len(scan.ranges), stride):
        r = scan.ranges[i]
        if scan.range_min <= r < scan.range_max:
            a = scan.angle_at(i) + (pose.yaw if pose else 0.0)
            points.append(((pose.x if pose else 0.0) + r*cos(a),
                           (pose.y if pose else 0.0) + r*sin(a)))
    return points


def _rigid_fit(source: list[tuple[float, float]], target: list[tuple[float, float]]) -> tuple[float, float, float]:
    sx, sy = mean(p[0] for p in source), mean(p[1] for p in source)
    tx, ty = mean(p[0] for p in target), mean(p[1] for p in target)
    cross = dot = 0.0
    for (x, y), (u, v) in zip(source, target):
        ax, ay, bx, by = x-sx, y-sy, u-tx, v-ty
        cross += ax*by - ay*bx
        dot += ax*bx + ay*by
    yaw = atan2(cross, dot)
    c, s = cos(yaw), sin(yaw)
    return tx - (c*sx-s*sy), ty - (s*sx+c*sy), yaw


class ICPScanMatcher:
    """Nearest-neighbour ICP with robust distance gating and rigid 2-D updates."""

    def __init__(self, max_correspondence_distance: float = 0.8,
                 max_iterations: int = 30, tolerance: float = 1e-4,
                 min_correspondences: int = 8) -> None:
        if max_correspondence_distance <= 0 or max_iterations < 1 or min_correspondences < 3:
            raise ValueError("Invalid ICP configuration")
        self.max_distance = max_correspondence_distance
        self.max_iterations = max_iterations
        self.tolerance = tolerance
        self.min_correspondences = min_correspondences

    def match(self, scan: LaserScan, initial_pose: Pose2D,
              target_points: list[tuple[float, float]]) -> ScanMatchResult:
        source = scan_points(scan, stride=2)
        if len(source) < self.min_correspondences or len(target_points) < self.min_correspondences:
            return ScanMatchResult(initial_pose, False, 0, 0, float("inf"))
        pose = initial_pose
        previous = float("inf")
        count = 0
        for iteration in range(1, self.max_iterations + 1):
            c, s = cos(pose.yaw), sin(pose.yaw)
            transformed = [(pose.x+c*x-s*y, pose.y+s*x+c*y) for x, y in source]
            pairs = []
            for point in transformed:
                nearest = min(target_points, key=lambda q: (q[0]-point[0])**2+(q[1]-point[1])**2)
                d = hypot(nearest[0]-point[0], nearest[1]-point[1])
                if d <= self.max_distance:
                    pairs.append((point, nearest))
            count = len(pairs)
            if count < self.min_correspondences:
                return ScanMatchResult(pose, False, iteration, count, float("inf"))
            dx, dy, dyaw = _rigid_fit([p[0] for p in pairs], [p[1] for p in pairs])
            cd, sd = cos(dyaw), sin(dyaw)
            pose = Pose2D(
                cd * pose.x - sd * pose.y + dx,
                sd * pose.x + cd * pose.y + dy,
                atan2(sin(pose.yaw + dyaw), cos(pose.yaw + dyaw)),
            )
            error = mean(hypot(a[0]-b[0], a[1]-b[1]) for a, b in pairs)
            if abs(previous-error) < self.tolerance and hypot(dx, dy) < self.tolerance and abs(dyaw) < self.tolerance:
                return ScanMatchResult(pose, True, iteration, count, error)
            previous = error
        # Exhausting the iteration budget is not convergence. Keep the best pose\n        # as a diagnostic, but let callers decide whether to fall back to odometry.\n        return ScanMatchResult(pose, False, self.max_iterations, count, previous)
