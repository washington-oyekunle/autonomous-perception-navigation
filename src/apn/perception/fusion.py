"""Lightweight association of visual tracks with LiDAR range returns.

This is a geometric nearest-neighbour association in the robot frame, not a
full Bayesian tracker. It demonstrates the sensor-fusion interface without
external dependencies.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, sin

from apn.models import LaserScan, Pose2D
from apn.perception.tracking import Track


@dataclass(frozen=True, slots=True)
class FusedObject:
    """A visual track optionally refined by a nearby LiDAR hit."""

    track_id: int
    image_x: float
    image_y: float
    range_m: float | None
    bearing_rad: float | None
    world_x: float | None
    world_y: float | None
    confidence: float


def associate_tracks_with_scan(
    tracks: list[Track],
    scan: LaserScan,
    pose: Pose2D,
    *,
    bearing_tolerance_rad: float = 0.12,
    max_range: float = 8.0,
) -> list[FusedObject]:
    """Match each track to the nearest LiDAR ray within an angular gate.

    Tracks without a matching return keep ``range_m=None``. World coordinates
    are only filled when a valid range is available.
    """
    results: list[FusedObject] = []
    for track in tracks:
        # Synthetic camera currently places landmarks in a simplified image
        # plane; treat track.x as a horizontal pixel offset mapped to bearing.
        # A neutral mapping is used so the interface is stable for later
        # calibrated cameras.
        estimated_bearing = (track.x - 160.0) * 0.004  # ~±0.64 rad FOV half
        best_idx: int | None = None
        best_delta = bearing_tolerance_rad
        for i, distance in enumerate(scan.ranges):
            if distance >= scan.range_max or distance > max_range:
                continue
            ray_bearing = scan.angle_at(i)
            delta = abs((ray_bearing - estimated_bearing + 3.14159) % 6.28318 - 3.14159)
            if delta < best_delta:
                best_delta = delta
                best_idx = i

        if best_idx is None:
            results.append(
                FusedObject(
                    track_id=track.track_id,
                    image_x=track.x,
                    image_y=track.y,
                    range_m=None,
                    bearing_rad=None,
                    world_x=None,
                    world_y=None,
                    confidence=0.3,
                )
            )
            continue

        distance = scan.ranges[best_idx]
        bearing = scan.angle_at(best_idx)
        world_angle = pose.yaw + bearing
        wx = pose.x + distance * cos(world_angle)
        wy = pose.y + distance * sin(world_angle)
        results.append(
            FusedObject(
                track_id=track.track_id,
                image_x=track.x,
                image_y=track.y,
                range_m=distance,
                bearing_rad=bearing,
                world_x=wx,
                world_y=wy,
                confidence=max(0.4, 1.0 - best_delta / bearing_tolerance_rad),
            )
        )
    return results
