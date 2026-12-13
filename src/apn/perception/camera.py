"""Deterministic pinhole-style camera for synthetic landmark scenes."""
from __future__ import annotations

from dataclasses import dataclass

from apn.models import Pose2D


@dataclass(frozen=True, slots=True)
class Landmark:
    landmark_id: int
    x: float
    y: float
    radius: float = 0.15


@dataclass(frozen=True, slots=True)
class ImageFrame:
    width: int
    height: int
    pixels: tuple[tuple[tuple[int, int, int], ...], ...]
    timestamp: float


@dataclass(frozen=True, slots=True)
class CameraConfig:
    width: int = 160
    height: int = 120
    horizontal_fov_rad: float = 1.2
    max_range: float = 8.0
    camera_height: float = 0.5


class SyntheticCamera:
    """Render visible landmarks as red disks in a robot-centric image.

    This is a deterministic perception test fixture, not a photorealistic
    renderer. Projection uses a pinhole horizontal camera model.
    """

    def __init__(self, config: CameraConfig = CameraConfig()) -> None:
        if config.width <= 0 or config.height <= 0 or config.max_range <= 0:
            raise ValueError("Camera dimensions and range must be positive")
        if not 0 < config.horizontal_fov_rad < 3.14159:
            raise ValueError("Horizontal field of view must be between 0 and pi")
        self.config = config

    def render(
        self, pose: Pose2D, landmarks: list[Landmark], timestamp: float = 0.0
    ) -> ImageFrame:
        cfg = self.config
        pixels = [[(18, 18, 22) for _ in range(cfg.width)] for _ in range(cfg.height)]
        focal = (cfg.width / 2) / __import__("math").tan(cfg.horizontal_fov_rad / 2)
        from math import cos, sin

        for landmark in landmarks:
            dx, dy = landmark.x - pose.x, landmark.y - pose.y
            forward = dx * cos(pose.yaw) + dy * sin(pose.yaw)
            lateral = -dx * sin(pose.yaw) + dy * cos(pose.yaw)
            if forward <= 0.05 or forward > cfg.max_range:
                continue
            u = round(cfg.width / 2 + focal * lateral / forward)
            v = round(cfg.height / 2)
            radius_px = max(1, round(focal * landmark.radius / forward))
            if u + radius_px < 0 or u - radius_px >= cfg.width:
                continue
            for py in range(max(0, v - radius_px), min(cfg.height, v + radius_px + 1)):
                for px in range(max(0, u - radius_px), min(cfg.width, u + radius_px + 1)):
                    if (px - u) ** 2 + (py - v) ** 2 <= radius_px**2:
                        pixels[py][px] = (235, 45, 35)
        return ImageFrame(
            cfg.width, cfg.height, tuple(tuple(row) for row in pixels), timestamp
        )
