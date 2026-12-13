"""2-D pose graph with sequential constraints, loop proposals, and relaxation."""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, sin
from apn.models import Pose2D


def relative_pose(a: Pose2D, b: Pose2D) -> Pose2D:
    dx, dy = b.x-a.x, b.y-a.y
    c, s = cos(a.yaw), sin(a.yaw)
    return Pose2D(c*dx+s*dy, -s*dx+c*dy, atan2(sin(b.yaw-a.yaw), cos(b.yaw-a.yaw)))


def compose(a: Pose2D, b: Pose2D) -> Pose2D:
    c, s = cos(a.yaw), sin(a.yaw)
    return Pose2D(a.x+c*b.x-s*b.y, a.y+s*b.x+c*b.y,
                  atan2(sin(a.yaw+b.yaw), cos(a.yaw+b.yaw)))


@dataclass(frozen=True, slots=True)
class PoseConstraint:
    source: int
    target: int
    measurement: Pose2D
    weight: float = 1.0
    loop_closure: bool = False


class PoseGraph:
    """Anchor-fixed pose graph; constraints encode source-to-target relative poses.

    Optimization uses iterative weighted relaxation. It is a lightweight
    optimizer suitable for this 2-D research baseline, not a replacement for
    g2o/Ceres on large graphs.
    """
    def __init__(self) -> None:
        self.poses: list[Pose2D] = []
        self.constraints: list[PoseConstraint] = []

    def add_pose(self, pose: Pose2D) -> int:
        self.poses.append(pose)
        return len(self.poses)-1

    def add_constraint(self, source: int, target: int, measurement: Pose2D,
                       weight: float = 1.0, loop_closure: bool = False) -> None:
        if source == target or min(source, target) < 0 or max(source, target) >= len(self.poses):
            raise ValueError("Constraint references invalid pose indices")
        if weight <= 0:
            raise ValueError("Constraint weight must be positive")
        self.constraints.append(PoseConstraint(source, target, measurement, weight, loop_closure))

    def optimize(self, iterations: int = 100, relaxation: float = 0.35) -> float:
        if iterations < 1 or not 0 < relaxation <= 1:
            raise ValueError("Invalid optimizer settings")
        if len(self.poses) < 2:
            return 0.0
        poses = list(self.poses)
        for _ in range(iterations):
            dx = [[0.0, 0.0, 0.0] for _ in poses]
            weights = [0.0 for _ in poses]
            for edge in self.constraints:
                predicted = compose(poses[edge.source], edge.measurement)
                actual = poses[edge.target]
                ex, ey = predicted.x-actual.x, predicted.y-actual.y
                ea = atan2(sin(predicted.yaw-actual.yaw), cos(predicted.yaw-actual.yaw))
                w = edge.weight
                if edge.target != 0:
                    dx[edge.target][0] -= ex*w
                    dx[edge.target][1] -= ey*w
                    dx[edge.target][2] -= ea*w
                    weights[edge.target] += w
                if edge.source != 0:
                    dx[edge.source][0] += ex*w
                    dx[edge.source][1] += ey*w
                    dx[edge.source][2] += ea*w
                    weights[edge.source] += w
            for i in range(1, len(poses)):
                if weights[i]:
                    x, y, a = dx[i]
                    p = poses[i]
                    poses[i] = Pose2D(p.x-relaxation*x/weights[i],
                                      p.y-relaxation*y/weights[i],
                                      p.yaw-relaxation*a/weights[i])
        self.poses = poses
        return self.total_error()

    def total_error(self) -> float:
        total = 0.0
        for edge in self.constraints:
            predicted = compose(self.poses[edge.source], edge.measurement)
            actual = self.poses[edge.target]
            total += edge.weight*(hypot(predicted.x-actual.x, predicted.y-actual.y)**2
                                  + atan2(sin(predicted.yaw-actual.yaw),
                                          cos(predicted.yaw-actual.yaw))**2)
        return total


class LoopClosureDetector:
    """Propose non-local revisits using spatial proximity and ICP fitness."""
    def __init__(self, min_separation: int = 20, radius: float = 1.5,
                 max_match_error: float = 0.18) -> None:
        self.min_separation, self.radius, self.max_match_error = min_separation, radius, max_match_error

    def candidates(self, poses: list[Pose2D], current: int) -> list[int]:
        p = poses[current]
        return [i for i, q in enumerate(poses[:current-self.min_separation])
                if hypot(p.x-q.x, p.y-q.y) <= self.radius]
