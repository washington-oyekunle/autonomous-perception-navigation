"""KITTI odometry sequence reader and 2-D LiDAR projection helpers.

Download sequences from the official KITTI odometry benchmark and point the
CLI at a sequence directory containing velodyne/ and poses.txt (or provide the
poses file separately). No dataset is redistributed with APN.
"""
from __future__ import annotations

from math import atan2, hypot, pi
from pathlib import Path
import struct

from apn.models import LaserScan, Pose2D


def load_kitti_poses(path: str | Path) -> list[Pose2D]:
    poses = []
    for line in Path(path).read_text().splitlines():
        values = [float(v) for v in line.split()]
        if len(values) != 12:
            continue
        # KITTI 3x4 row-major transform; extract planar yaw from R.
        x, y = values[3], values[7]
        yaw = atan2(values[4], values[0])
        poses.append(Pose2D(x, y, yaw))
    if not poses:
        raise ValueError(f"No KITTI poses found in {path}")
    return poses


def load_velodyne_scan(path: str | Path, *, bins: int = 720,
                       range_min: float = 0.5, range_max: float = 50.0) -> LaserScan:
    raw = Path(path).read_bytes()
    if len(raw) % 16:
        raise ValueError(f"Invalid KITTI Velodyne file length: {path}")
    ranges = [range_max] * bins
    for offset in range(0, len(raw), 16):
        x, y, _z, _intensity = struct.unpack_from("<ffff", raw, offset)
        distance = hypot(x, y)
        if range_min <= distance < range_max:
            angle = atan2(y, x)
            index = int((angle + pi) / (2*pi) * bins) % bins
            ranges[index] = min(ranges[index], distance)
    return LaserScan(tuple(ranges), -pi, 2*pi/bins, range_min, range_max)


def load_kitti_sequence(sequence_dir: str | Path, poses_path: str | Path | None = None):
    root = Path(sequence_dir)
    pose_file = Path(poses_path) if poses_path else root / "poses.txt"
    scans_dir = root / "velodyne"
    files = sorted(scans_dir.glob("*.bin"))
    poses = load_kitti_poses(pose_file)
    count = min(len(files), len(poses))
    if count == 0:
        raise ValueError("KITTI sequence must contain matching Velodyne scans and poses")
    return [(load_velodyne_scan(files[i]), poses[i]) for i in range(count)]
