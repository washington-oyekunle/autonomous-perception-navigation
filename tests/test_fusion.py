"""Sensor-fusion association tests."""
from __future__ import annotations

from apn.models import LaserScan, Pose2D
from apn.perception.fusion import associate_tracks_with_scan
from apn.perception.tracking import Track


def test_associate_empty_tracks() -> None:
    scan = LaserScan(
        ranges=(2.0, 2.5, 3.0),
        angle_min=-0.2,
        angle_increment=0.2,
        range_min=0.05,
        range_max=10.0,
    )
    fused = associate_tracks_with_scan([], scan, Pose2D(0.0, 0.0, 0.0))
    assert fused == []


def test_associate_produces_fused_objects() -> None:
    scan = LaserScan(
        ranges=(1.5,) * 21,
        angle_min=-1.0,
        angle_increment=0.1,
        range_min=0.05,
        range_max=8.0,
    )
    tracks = [
        Track(track_id=1, x=160.0, y=100.0, velocity_x=0.0, velocity_y=0.0, age=1, missed=0, confidence=0.9),
        Track(track_id=2, x=200.0, y=110.0, velocity_x=0.0, velocity_y=0.0, age=1, missed=0, confidence=0.8),
    ]
    fused = associate_tracks_with_scan(tracks, scan, Pose2D(0.0, 0.0, 0.0))
    assert len(fused) == 2
    assert fused[0].track_id == 1
    # At least one should get a range because the synthetic bearing is near centre.
    assert any(f.range_m is not None for f in fused)
