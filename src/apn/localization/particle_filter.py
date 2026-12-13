"""Monte-Carlo localization with range-to-known-landmark observations."""
from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, exp, hypot, log, pi, sin
from random import Random

from apn.models import Pose2D


@dataclass(frozen=True, slots=True)
class RangeObservation:
    landmark_x: float
    landmark_y: float
    distance: float
    std: float = 0.2


class ParticleFilter:
    """Simple MCL implementation for a known landmark map."""

    def __init__(self, initial: Pose2D, *, count: int = 500, seed: int | None = 7,
                 position_spread: float = 0.2, yaw_spread: float = 0.1) -> None:
        if count < 20 or position_spread < 0 or yaw_spread < 0:
            raise ValueError("Invalid particle filter configuration")
        self.rng = Random(seed)
        self.particles = [
            [initial.x + self.rng.gauss(0, position_spread),
             initial.y + self.rng.gauss(0, position_spread),
             initial.yaw + self.rng.gauss(0, yaw_spread)]
            for _ in range(count)
        ]
        self.weights = [1.0 / count] * count

    @property
    def estimate(self) -> Pose2D:
        x = sum(p[0] * w for p, w in zip(self.particles, self.weights))
        y = sum(p[1] * w for p, w in zip(self.particles, self.weights))
        s = sum(sin(p[2]) * w for p, w in zip(self.particles, self.weights))
        c = sum(cos(p[2]) * w for p, w in zip(self.particles, self.weights))
        return Pose2D(x, y, atan2(s, c))

    def predict(self, linear: float, angular: float, dt: float,
                linear_noise: float = 0.03, angular_noise: float = 0.02) -> None:
        if dt <= 0 or linear_noise < 0 or angular_noise < 0:
            raise ValueError("Invalid prediction parameters")
        for p in self.particles:
            v = linear + self.rng.gauss(0, linear_noise)
            w = angular + self.rng.gauss(0, angular_noise)
            mid = p[2] + 0.5 * w * dt
            p[0] += v * cos(mid) * dt
            p[1] += v * sin(mid) * dt
            p[2] = (p[2] + w * dt + pi) % (2*pi) - pi

    def update_ranges(self, observations: list[RangeObservation]) -> Pose2D:
        if not observations:
            return self.estimate
        log_weights = []
        for p in self.particles:
            score = 0.0
            for obs in observations:
                if obs.std <= 0 or obs.distance < 0:
                    raise ValueError("Invalid range observation")
                predicted = hypot(obs.landmark_x - p[0], obs.landmark_y - p[1])
                error = (obs.distance - predicted) / obs.std
                score += -0.5 * error * error - log(obs.std)
            log_weights.append(score)
        peak = max(log_weights)
        weights = [exp(max(-700.0, value - peak)) for value in log_weights]
        total = sum(weights)
        self.weights = [w / total for w in weights]
        posterior = self.estimate
        # Systematic resampling controls particle impoverishment better than
        # independently sampling every particle.
        count = len(self.particles)
        cumulative = []
        running = 0.0
        for weight in self.weights:
            running += weight
            cumulative.append(running)
        start = self.rng.random() / count
        indices = []
        j = 0
        for i in range(count):
            point = start + i / count
            while j < count - 1 and point > cumulative[j]:
                j += 1
            indices.append(j)
        self.particles = [self.particles[index][:] for index in indices]
        self.weights = [1.0 / count] * count
        return posterior
