"""Sensor noise, bias, dropout, and ideal measurement models."""

from __future__ import annotations

import numpy as np

from engine.config import SensorChannelConfig
from engine.math.frames import quaternion_from_euler, world_to_body
from engine.math.quaternions import quat_to_rotation_matrix
from engine.sensors.base import GPS, Barometer, Gyroscope, IMUAccelerometer, Magnetometer


def _truth(accel=None, omega=None, position=None, quaternion=None):
    return {
        "specific_force": np.zeros(3) if accel is None else np.asarray(accel, dtype=float),
        "angular_velocity_body": np.zeros(3) if omega is None else np.asarray(omega, dtype=float),
        "position": np.zeros(3) if position is None else np.asarray(position, dtype=float),
        "quaternion": np.array([0.0, 0.0, 0.0, 1.0]) if quaternion is None else quaternion,
        "range_down": 1.5,
        "range_forward": 4.0,
    }


def test_stationary_accelerometer_ideal_is_one_g():
    sensor = IMUAccelerometer(SensorChannelConfig(hz=200, noise_std=0.0, bias=0.0), seed=1)
    sample = sensor.sample(_truth(accel=[0.0, 0.0, 9.80665]), 0.0, 0.005)
    assert sample.ideal is not None
    assert np.allclose(sample.ideal, [0.0, 0.0, 9.80665])
    assert sensor.units == "m/s^2"


def test_gyro_reports_body_rate_in_radians():
    sensor = Gyroscope(SensorChannelConfig(hz=200, noise_std=0.0), seed=2)
    sample = sensor.sample(_truth(omega=[0.1, -0.2, 0.3]), 0.0, 0.005)
    assert np.allclose(sample.delivered, [0.1, -0.2, 0.3])
    assert sensor.units == "rad/s"


def test_noise_statistics_and_seed_reproducibility():
    config = SensorChannelConfig(hz=100, noise_std=1.0, bias=0.0)
    first = IMUAccelerometer(config, seed=11)
    second = IMUAccelerometer(config, seed=11)
    other = IMUAccelerometer(config, seed=12)
    truth = _truth(accel=[0.0, 0.0, 0.0])
    a = []
    b = []
    c = []
    for index in range(400):
        time = index / 100
        a.append(first.sample(truth, time, 0.01).noisy)
        b.append(second.sample(truth, time, 0.01).noisy)
        c.append(other.sample(truth, time, 0.01).noisy)
    a = np.asarray(a)
    b = np.asarray(b)
    c = np.asarray(c)
    assert np.allclose(a, b)
    assert not np.allclose(a, c)
    assert abs(float(np.mean(a[:, 0]))) < 0.15
    assert abs(float(np.std(a[:, 0])) - 1.0) < 0.15


def test_bias_shifts_the_mean():
    sensor = IMUAccelerometer(SensorChannelConfig(hz=50, noise_std=0.0, bias=[0.3, -0.2, 0.1]), seed=3)
    sample = sensor.sample(_truth(accel=[0.0, 0.0, 9.8]), 0.0, 0.02)
    assert np.allclose(sample.noisy, [0.3, -0.2, 9.9])


def test_dropout_marks_sample_unavailable():
    sensor = GPS(SensorChannelConfig(hz=5, dropout_probability=1.0), seed=4)
    sample = sensor.sample(_truth(position=[1.0, 2.0, 3.0]), 0.0, 0.2)
    assert sample.status == "unavailable"
    assert sample.delivered is None


def test_gps_denial_is_explicit():
    sensor = GPS(SensorChannelConfig(hz=5), seed=5, mode="denied")
    sample = sensor.sample(_truth(position=[1.0, 0.0, 2.0]), 1.0, 0.2)
    assert sample.status == "unavailable"


def test_latency_delays_delivery():
    sensor = Barometer(SensorChannelConfig(hz=10, noise_std=0.0, latency_s=0.2), seed=6)
    first = sensor.sample(_truth(position=[0.0, 0.0, 5.0]), 0.0, 0.1)
    assert first.status == "delayed"
    assert first.delivered is None
    second = sensor.sample(_truth(position=[0.0, 0.0, 5.2]), 0.2, 0.1)
    assert second.delivered is not None
    assert np.isclose(second.delivered[0], 5.0)


def test_magnetometer_is_the_body_frame_field_not_yaw():
    field = np.array([10.0, 0.0, 0.0])
    sensor = Magnetometer(SensorChannelConfig(hz=50, noise_std=0.0), seed=8, field_ut=field)
    yaw = np.pi / 2
    quaternion = quaternion_from_euler(0.0, 0.0, yaw)
    sample = sensor.sample(_truth(quaternion=quaternion), 0.0, 0.02)
    expected = world_to_body(quaternion, field)
    assert np.allclose(sample.ideal, expected)
    assert not np.allclose(sample.ideal, [yaw, 0.0, 0.0])
    assert sensor.units == "uT"


def test_barometer_pressure_matches_isa_at_sea_level():
    sensor = Barometer(SensorChannelConfig(hz=10, noise_std=0.0, bias=0.0), seed=9)
    sensor.sample(_truth(position=[0.0, 0.0, 0.0]), 0.0, 0.1)
    assert sensor.pressure_pa == pytest_approx(101325.0, rel=1e-3)


def pytest_approx(value, rel=1e-6):
    import pytest

    return pytest.approx(value, rel=rel)


def test_rotation_used_by_mag_is_consistent():
    quaternion = quaternion_from_euler(0.0, 0.0, 0.0)
    assert np.allclose(quat_to_rotation_matrix(quaternion), np.eye(3))
