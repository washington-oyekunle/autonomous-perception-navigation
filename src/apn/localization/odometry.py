"""Differential-drive wheel odometry with optional Gaussian noise.

This module produces an *estimated* pose from commanded velocities. It is
intentionally separate from simulator ground truth so localization error can
be measured and later fused with exteroceptive sensors.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, sin
from random import Random

from apn.models import Pose2D


@dataclass(frozen=True, slots=True)
class OdometryConfig:
    """Noise and bias parameters for wheel odometry.

    Standard deviations are applied per second of motion and scaled by dt.
    Set all noise terms to zero for deterministic dead reckoning.
    """

    linear_std: float = 0.0
    angular_std: float = 0.0
    linear_bias: float = 0.0
    angular_bias: float = 0.0
    seed: int | None = None


class WheelOdometry:
    """Integrate body-frame velocity commands into an estimated pose."""

    def __init__(self, initial: Pose2D, config: OdometryConfig | None = None) -> None:
        self.config = config or OdometryConfig()
        self._rng = Random(self.config.seed)
        self.pose = Pose2D(initial.x, initial.y, initial.yaw)
        self.distance_travelled = 0.0
        self.steps = 0

    def reset(self, pose: Pose2D) -> None:
        self.pose = Pose2D(pose.x, pose.y, pose.yaw)
        self.distance_travelled = 0.0
        self.steps = 0

    def integrate(self, linear: float, angular: float, dt: float) -> Pose2D:
        """Advance the estimated pose by one control step."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        cfg = self.config
        v = linear + cfg.linear_bias
        w = angular + cfg.angular_bias
        if cfg.linear_std > 0:
            v += self._rng.gauss(0.0, cfg.linear_std * (dt ** 0.5))
        if cfg.angular_std > 0:
            w += self._rng.gauss(0.0, cfg.angular_std * (dt ** 0.5))

        mid_yaw = self.pose.yaw + 0.5 * w * dt
        dx = v * cos(mid_yaw) * dt
        dy = v * sin(mid_yaw) * dt
        new_yaw = (self.pose.yaw + w * dt + pi) % (2 * pi) - pi
        self.pose = Pose2D(self.pose.x + dx, self.pose.y + dy, new_yaw)
        self.distance_travelled += abs(v) * dt
        self.steps += 1
        return self.pose

    def pose_error(self, truth: Pose2D) -> tuple[float, float]:
        """Return (position_error_m, yaw_error_rad) relative to ground truth."""
        from math import hypot

        pos_err = hypot(self.pose.x - truth.x, self.pose.y - truth.y)
        yaw_err = (self.pose.yaw - truth.yaw + pi) % (2 * pi) - pi
        return pos_err, yaw_err
