"""Tests for wheel odometry and dead-reckoning error measurement."""
from __future__ import annotations

from math import pi

from apn.localization.odometry import OdometryConfig, WheelOdometry
from apn.models import Pose2D


def test_deterministic_odometry_matches_integration() -> None:
    odom = WheelOdometry(Pose2D(0.0, 0.0, 0.0), OdometryConfig())
    odom.integrate(1.0, 0.0, 1.0)
    assert abs(odom.pose.x - 1.0) < 1e-9
    assert abs(odom.pose.y) < 1e-9
    assert abs(odom.distance_travelled - 1.0) < 1e-9


def test_noisy_odometry_is_seeded() -> None:
    cfg = OdometryConfig(linear_std=0.1, angular_std=0.05, seed=42)
    a = WheelOdometry(Pose2D(0.0, 0.0, 0.0), cfg)
    b = WheelOdometry(Pose2D(0.0, 0.0, 0.0), OdometryConfig(linear_std=0.1, angular_std=0.05, seed=42))
    for _ in range(20):
        a.integrate(0.5, 0.1, 0.1)
        b.integrate(0.5, 0.1, 0.1)
    assert abs(a.pose.x - b.pose.x) < 1e-12
    assert abs(a.pose.y - b.pose.y) < 1e-12


def test_pose_error() -> None:
    odom = WheelOdometry(Pose2D(1.0, 2.0, 0.1), OdometryConfig())
    pos_err, yaw_err = odom.pose_error(Pose2D(1.0, 2.0, 0.1))
    assert pos_err < 1e-12
    assert abs(yaw_err) < 1e-12
    pos_err, yaw_err = odom.pose_error(Pose2D(2.0, 2.0, 0.1 + pi / 2))
    assert abs(pos_err - 1.0) < 1e-9
    assert abs(abs(yaw_err) - pi / 2) < 1e-9
