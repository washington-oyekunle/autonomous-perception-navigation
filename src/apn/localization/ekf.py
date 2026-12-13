"""Dependency-free planar EKF for differential-drive odometry and landmark fixes."""
from __future__ import annotations

from dataclasses import dataclass, field
from math import cos, pi, sin
from apn.models import Pose2D


def _wrap(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


@dataclass
class ExtendedKalmanFilter:
    """State [x, y, yaw, gyro_bias]; covariance is a 4x4 matrix.

    Prediction uses wheel linear velocity and IMU yaw rate. Optional absolute
    pose fixes update x/y/yaw with a diagonal measurement covariance.
    """

    pose: Pose2D
    gyro_bias: float = 0.0
    process_noise: tuple[float, float, float, float] = (0.015, 0.015, 0.008, 0.0002)
    linear_velocity: float = 0.0
    covariance: list[list[float]] = field(default_factory=lambda: [
        [0.1, 0.0, 0.0, 0.0], [0.0, 0.1, 0.0, 0.0],
        [0.0, 0.0, 0.05, 0.0], [0.0, 0.0, 0.0, 0.01],
    ])

    def predict(self, linear_velocity: float, measured_yaw_rate: float, dt: float) -> Pose2D:
        if dt <= 0:
            raise ValueError("dt must be positive")
        yaw_rate = measured_yaw_rate - self.gyro_bias
        mid = self.pose.yaw + 0.5 * yaw_rate * dt
        self.pose = Pose2D(
            self.pose.x + linear_velocity * cos(mid) * dt,
            self.pose.y + linear_velocity * sin(mid) * dt,
            _wrap(self.pose.yaw + yaw_rate * dt),
        )
        # First-order Jacobian of the motion model.
        f = [
            [1.0, 0.0, -linear_velocity * sin(mid) * dt, 0.5 * linear_velocity * sin(mid) * dt * dt],
            [0.0, 1.0,  linear_velocity * cos(mid) * dt, -0.5 * linear_velocity * cos(mid) * dt * dt],
            [0.0, 0.0, 1.0, -dt],
            [0.0, 0.0, 0.0, 1.0],
        ]
        fp = _matmul(f, self.covariance)
        self.covariance = _matmul(fp, _transpose(f))
        for i, q in enumerate(self.process_noise):
            self.covariance[i][i] += q * dt
        return self.pose

    def predict_imu(self, measured_forward_acceleration: float, measured_yaw_rate: float, dt: float) -> Pose2D:
        """Integrate IMU forward acceleration and gyro rate between fixes.

        Velocity is maintained as a lightweight auxiliary state; wheel
        odometry can periodically correct it in a fuller error-state EKF.
        """
        if dt <= 0:
            raise ValueError("dt must be positive")
        self.linear_velocity += measured_forward_acceleration * dt
        return self.predict(self.linear_velocity, measured_yaw_rate, dt)

    def update_pose(self, measurement: Pose2D, variance: tuple[float, float, float] = (0.04, 0.04, 0.02)) -> Pose2D:
        if any(v <= 0 for v in variance):
            raise ValueError("Measurement variances must be positive")
        state = [self.pose.x, self.pose.y, self.pose.yaw, self.gyro_bias]
        residual = [measurement.x - state[0], measurement.y - state[1], _wrap(measurement.yaw - state[2])]
        # H selects x/y/yaw. S is the corresponding 3x3 covariance + R.
        s = [[self.covariance[i][j] + (variance[i] if i == j else 0.0) for j in range(3)] for i in range(3)]
        inv_s = _inverse3(s)
        pht = [[self.covariance[i][j] for j in range(3)] for i in range(4)]
        k = _matmul(pht, inv_s)
        correction = [sum(k[i][j] * residual[j] for j in range(3)) for i in range(4)]
        state = [state[i] + correction[i] for i in range(4)]
        state[2] = _wrap(state[2])
        self.pose = Pose2D(state[0], state[1], state[2])
        self.gyro_bias = state[3]
        # Joseph-stable simplified covariance update for H=[I3 0].
        ikh = [[(1.0 if i == j else 0.0) - (k[i][j] if j < 3 else 0.0) for j in range(4)] for i in range(4)]
        self.covariance = _matmul(_matmul(ikh, self.covariance), _transpose(ikh))
        for i in range(4):
            for j in range(4):
                self.covariance[i][j] += sum(k[i][m] * variance[m] * k[j][m] for m in range(3))
        return self.pose


def _transpose(a):
    return [list(row) for row in zip(*a)]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def _inverse3(a):
    det = (a[0][0] * (a[1][1]*a[2][2]-a[1][2]*a[2][1])
           - a[0][1] * (a[1][0]*a[2][2]-a[1][2]*a[2][0])
           + a[0][2] * (a[1][0]*a[2][1]-a[1][1]*a[2][0]))
    if abs(det) < 1e-12:
        raise ValueError("Singular innovation covariance")
    c = [
        [a[1][1]*a[2][2]-a[1][2]*a[2][1], a[0][2]*a[2][1]-a[0][1]*a[2][2], a[0][1]*a[1][2]-a[0][2]*a[1][1]],
        [a[1][2]*a[2][0]-a[1][0]*a[2][2], a[0][0]*a[2][2]-a[0][2]*a[2][0], a[0][2]*a[1][0]-a[0][0]*a[1][2]],
        [a[1][0]*a[2][1]-a[1][1]*a[2][0], a[0][1]*a[2][0]-a[0][0]*a[2][1], a[0][0]*a[1][1]-a[0][1]*a[1][0]],
    ]
    return [[v / det for v in row] for row in c]
