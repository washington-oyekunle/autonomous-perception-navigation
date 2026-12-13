"""Planar IMU sensor model with bias, white noise, and deterministic seeding."""
from __future__ import annotations

from dataclasses import dataclass
from math import pi
from random import Random

from apn.models import Pose2D


@dataclass(frozen=True, slots=True)
class IMUConfig:
    gyro_bias: float = 0.0
    accel_bias: float = 0.0
    gyro_noise_std: float = 0.002
    accel_noise_std: float = 0.02
    gravity: float = 9.80665
    seed: int | None = None

    def __post_init__(self) -> None:
        if min(self.gyro_noise_std, self.accel_noise_std, self.gravity) < 0:
            raise ValueError("Noise and gravity parameters must be non-negative")


@dataclass(frozen=True, slots=True)
class IMUMeasurement:
    timestamp: float
    angular_velocity_z: float
    linear_acceleration_x: float


class IMU2D:
    """Generate yaw-rate and forward-acceleration observations."""

    def __init__(self, config: IMUConfig | None = None) -> None:
        self.config = config or IMUConfig()
        self._rng = Random(self.config.seed)
        self._previous_speed = 0.0
        self._timestamp = 0.0

    def sample(self, linear_speed: float, angular_speed: float, dt: float) -> IMUMeasurement:
        if dt <= 0:
            raise ValueError("dt must be positive")
        acceleration = (linear_speed - self._previous_speed) / dt
        self._previous_speed = linear_speed
        self._timestamp += dt
        cfg = self.config
        return IMUMeasurement(
            timestamp=self._timestamp,
            angular_velocity_z=angular_speed + cfg.gyro_bias + self._rng.gauss(0, cfg.gyro_noise_std),
            linear_acceleration_x=acceleration + cfg.accel_bias + self._rng.gauss(0, cfg.accel_noise_std),
        )

    def reset(self) -> None:
        self._previous_speed = 0.0
        self._timestamp = 0.0
        self._rng = Random(self.config.seed)
