"""Coordinate frames and quaternion conventions."""

from __future__ import annotations

import numpy as np
from hypothesis import given
from hypothesis import strategies as st
from scipy.spatial.transform import Rotation

from engine.math.frames import (
    body_to_world,
    euler_from_quaternion,
    gravity_vector,
    quaternion_from_euler,
    specific_force,
    world_to_body,
)
from engine.math.quaternions import (
    quat_multiply,
    quat_normalize,
    quat_to_rotation_matrix,
    rotate_vector,
)


def test_identity_rotation_leaves_vectors_unchanged():
    identity = np.array([0.0, 0.0, 0.0, 1.0])
    vector = np.array([1.2, -0.4, 0.5])
    assert np.allclose(rotate_vector(identity, vector), vector)
    assert np.allclose(quat_to_rotation_matrix(identity), np.eye(3))


def test_yaw_ninety_degrees_maps_forward_to_north():
    quaternion = quaternion_from_euler(0.0, 0.0, np.pi / 2.0)
    mapped = body_to_world(quaternion, np.array([1.0, 0.0, 0.0]))
    assert np.allclose(mapped, [0.0, 1.0, 0.0], atol=1e-8)


def test_pitch_ninety_degrees_points_thrust_east():
    quaternion = quaternion_from_euler(0.0, np.pi / 2.0, 0.0)
    mapped = body_to_world(quaternion, np.array([0.0, 0.0, 1.0]))
    assert np.allclose(mapped, [1.0, 0.0, 0.0], atol=1e-8)


def test_roll_ninety_degrees_points_left_axis_up():
    quaternion = quaternion_from_euler(np.pi / 2.0, 0.0, 0.0)
    mapped = body_to_world(quaternion, np.array([0.0, 1.0, 0.0]))
    assert np.allclose(mapped, [0.0, 0.0, 1.0], atol=1e-8)


def test_inverse_transform_round_trip():
    quaternion = quaternion_from_euler(0.2, -0.3, 0.8)
    vector = np.array([0.4, -1.2, 2.0])
    assert np.allclose(world_to_body(quaternion, body_to_world(quaternion, vector)), vector)


def test_normalise_repairs_scaled_quaternion():
    scaled = np.array([0.0, 0.0, 0.2, 0.2])
    normalised = quat_normalize(scaled)
    assert np.isclose(np.linalg.norm(normalised), 1.0)


def test_matches_scipy_for_a_known_rotation():
    roll, pitch, yaw = 0.3, -0.4, 1.1
    quaternion = quaternion_from_euler(roll, pitch, yaw)
    scipy_matrix = Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()
    # SciPy intrinsic XYZ is Rz(yaw) @ Ry(pitch) @ Rx(roll), matching AeroSim.
    assert np.allclose(quat_to_rotation_matrix(quaternion), scipy_matrix, atol=1e-8)
    scipy_quat = Rotation.from_matrix(scipy_matrix).as_quat()
    assert np.allclose(np.abs(quaternion), np.abs(scipy_quat), atol=1e-8)


def test_gravity_is_down_and_stationary_specific_force_is_up():
    gravity = gravity_vector(9.80665)
    assert gravity[2] < 0.0
    reading = specific_force(np.zeros(3), np.array([0.0, 0.0, 0.0, 1.0]), 9.80665)
    assert np.allclose(reading, [0.0, 0.0, 9.80665], atol=1e-8)


def test_freefall_specific_force_is_zero():
    acceleration = gravity_vector(9.80665)
    reading = specific_force(acceleration, np.array([0.0, 0.0, 0.0, 1.0]), 9.80665)
    assert np.allclose(reading, np.zeros(3), atol=1e-8)


def test_euler_round_trip_away_from_the_pitch_singularity():
    original = np.array([0.4, -0.5, 1.2])
    recovered = euler_from_quaternion(quaternion_from_euler(*original))
    assert np.allclose(recovered, original, atol=1e-8)


@given(
    st.tuples(
        st.floats(-1.2, 1.2, allow_nan=False, allow_infinity=False),
        st.floats(-1.0, 1.0, allow_nan=False, allow_infinity=False),
        st.floats(-3.14, 3.14, allow_nan=False, allow_infinity=False),
    )
)
def test_quaternion_round_trip_property(angles):
    quaternion = quat_normalize(quaternion_from_euler(*angles))
    matrix = quat_to_rotation_matrix(quaternion)
    assert np.isclose(np.linalg.norm(quaternion), 1.0)
    assert np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6)
    assert np.isclose(np.linalg.det(matrix), 1.0, atol=1e-6)


def test_quaternion_multiply_identity():
    quaternion = quaternion_from_euler(0.2, 0.1, -0.4)
    identity = np.array([0.0, 0.0, 0.0, 1.0])
    assert np.allclose(quat_multiply(quaternion, identity), quaternion)
