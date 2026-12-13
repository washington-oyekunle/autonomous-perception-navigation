from apn.localization.ekf import ExtendedKalmanFilter
from apn.localization.imu import IMU2D, IMUConfig
from apn.localization.particle_filter import ParticleFilter, RangeObservation
from apn.models import Pose2D


def test_imu_is_reproducible_and_reports_acceleration():
    imu = IMU2D(IMUConfig(gyro_noise_std=0, accel_noise_std=0, seed=2))
    sample = imu.sample(1.0, 0.2, 0.5)
    assert sample.angular_velocity_z == 0.2
    assert sample.linear_acceleration_x == 2.0


def test_ekf_prediction_and_pose_update():
    ekf = ExtendedKalmanFilter(Pose2D(0, 0, 0))
    ekf.predict(1.0, 0.0, 1.0)
    assert abs(ekf.pose.x - 1.0) < 1e-6
    ekf.predict_imu(0.5, 0.0, 1.0)
    assert ekf.pose.x > 1.0
    ekf.update_pose(Pose2D(0.9, 0.0, 0.0))
    assert abs(ekf.pose.x - 0.9) < abs(1.5 - 0.9)


def test_particle_filter_no_observations_keeps_current_estimate():
    pf = ParticleFilter(Pose2D(0, 0, 0), count=50, seed=1)
    before = pf.estimate
    assert pf.update_ranges([]) == before


def test_particle_filter_converges_toward_range_fix():
    pf = ParticleFilter(Pose2D(0, 0, 0), count=300, seed=3, position_spread=0.5)
    pf.update_ranges([RangeObservation(5, 0, 4.0, 0.15)])
    assert abs(pf.estimate.x - 1.0) < 0.7
