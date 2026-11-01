"""Estimator behaviour away from the physics engine."""

from __future__ import annotations

import numpy as np

from engine.estimation.filters import StateEstimator
from engine.math.frames import quaternion_from_euler, world_to_body
from engine.math.quaternions import quaternion_angle


def test_level_specific_force_does_not_create_phantom_acceleration():
    estimate = StateEstimator(9.80665, np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, 0.0, 1.0]))
    for _ in range(150):
        estimate.predict(np.array([0.0, 0.0, 9.80665]), np.zeros(3), 0.01)
    assert np.allclose(estimate.velocity, 0.0, atol=0.05)
    assert np.allclose(estimate.position, [0.0, 0.0, 1.0], atol=0.05)


def test_gps_outage_increases_horizontal_uncertainty():
    estimate = StateEstimator(9.80665, np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))
    accel = np.array([0.0, 0.0, 9.80665])
    for _ in range(30):
        estimate.predict(accel, np.zeros(3), 0.01)
        estimate.update_gps(np.array([0.0, 0.0, 0.0]))
    before = float(estimate.covariance[0, 0])
    for _ in range(80):
        estimate.predict(accel, np.zeros(3), 0.01)
    assert float(estimate.covariance[0, 0]) > before


def test_complementary_filter_reduces_a_static_tilt_error():
    truth = quaternion_from_euler(0.35, -0.2, 0.0)
    estimate = StateEstimator(9.80665, np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]))
    specific = world_to_body(truth, np.array([0.0, 0.0, 9.80665]))
    initial = quaternion_angle(estimate.quaternion, truth)
    for _ in range(400):
        estimate.predict(specific, np.zeros(3), 0.01)
    assert quaternion_angle(estimate.quaternion, truth) < initial * 0.5
