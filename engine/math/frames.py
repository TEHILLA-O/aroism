"""ENU world and FLU body frames.

World (ENU): +X East, +Y North, +Z Up.
Body (FLU): +X Forward, +Y Left, +Z Up.

Yaw is measured from East toward North. A zero yaw aligns body forward with
world East. Positive yaw, pitch, and roll follow the right-hand rule about
body/world Z, Y, and X.

Euler angles use the ZYX sequence ``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``.
Pitch of ±90° is singular: roll and yaw are not uniquely observable there.
Presentation code must not feed those Euler angles back into the integrator.
Internal integration uses quaternions.
"""

from __future__ import annotations

import numpy as np

from engine.math.quaternions import (
    quat_to_rotation_matrix,
    rotation_matrix_to_quat,
)


def rotation_matrix_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return rotation_matrix_to_quat(rotation_matrix_from_euler(roll, pitch, yaw))


def euler_from_rotation_matrix(rotation: np.ndarray) -> np.ndarray:
    """Return roll, pitch, yaw in radians.

    Near pitch = ±π/2 the roll/yaw split is undefined. The fallback sets roll
    to 0 and folds the remaining rotation into yaw.
    """
    matrix = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    pitch = float(np.arctan2(-matrix[2, 0], np.hypot(matrix[2, 1], matrix[2, 2])))
    if abs(np.cos(pitch)) < 1e-6:
        roll = 0.0
        yaw = float(np.arctan2(-matrix[0, 1], matrix[1, 1]))
    else:
        roll = float(np.arctan2(matrix[2, 1], matrix[2, 2]))
        yaw = float(np.arctan2(matrix[1, 0], matrix[0, 0]))
    return np.array([roll, pitch, yaw])


def euler_from_quaternion(q: np.ndarray) -> np.ndarray:
    return euler_from_rotation_matrix(quat_to_rotation_matrix(q))


def body_to_world(q: np.ndarray, vector_body: np.ndarray) -> np.ndarray:
    return quat_to_rotation_matrix(q) @ np.asarray(vector_body, dtype=np.float64).reshape(3)


def world_to_body(q: np.ndarray, vector_world: np.ndarray) -> np.ndarray:
    return quat_to_rotation_matrix(q).T @ np.asarray(vector_world, dtype=np.float64).reshape(3)


def world_angular_velocity_to_body(q: np.ndarray, omega_world: np.ndarray) -> np.ndarray:
    """PyBullet reports angular velocity in the world frame."""
    return world_to_body(q, omega_world)


def gravity_vector(gravity: float) -> np.ndarray:
    """Acceleration due to gravity in the ENU world frame."""
    return np.array([0.0, 0.0, -abs(float(gravity))])


def specific_force(
    acceleration_world: np.ndarray,
    quaternion: np.ndarray,
    gravity: float,
) -> np.ndarray:
    """Ideal accelerometer specific force in the body frame, m/s².

    A stationary, level vehicle reads approximately ``[0, 0, +g]``.
    A vehicle in free fall reads approximately zero. This is proper
    acceleration, not coordinate acceleration.
    """
    kinematic = np.asarray(acceleration_world, dtype=np.float64).reshape(3)
    non_gravitational = kinematic - gravity_vector(gravity)
    return world_to_body(quaternion, non_gravitational)


def vee(skew: np.ndarray) -> np.ndarray:
    matrix = np.asarray(skew, dtype=np.float64).reshape(3, 3)
    return np.array([matrix[2, 1], matrix[0, 2], matrix[1, 0]])


def attitude_error(rotation: np.ndarray, desired: np.ndarray) -> np.ndarray:
    """Body-frame rotation vector that rotates ``rotation`` toward ``desired``.

    Uses the vee map from geometric attitude control:
    ``e_R = 0.5 vee(R_d^T R - R^T R_d)``. The restoring torque is ``-K e_R``.
    """
    error_matrix = desired.T @ rotation - rotation.T @ desired
    return 0.5 * vee(error_matrix)


def wrap_pi(angle: float) -> float:
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def enu_to_geodetic(
    east_m: float,
    north_m: float,
    up_m: float,
    latitude0_rad: float,
    longitude0_rad: float,
    altitude0_m: float,
) -> tuple[float, float, float]:
    """Local tangent-plane conversion. Radii of curvature depend on latitude.

    Accurate for local flights of a few kilometres. This is not a geodetic
    library for transcontinental distances.
    """
    equatorial = 6378137.0
    eccentricity_sq = 6.69437999014e-3
    sin_lat = np.sin(latitude0_rad)
    prime_vertical = equatorial / np.sqrt(1.0 - eccentricity_sq * sin_lat**2)
    meridional = equatorial * (1.0 - eccentricity_sq) / (1.0 - eccentricity_sq * sin_lat**2) ** 1.5
    latitude = latitude0_rad + north_m / meridional
    cosine = np.cos(latitude0_rad)
    if abs(float(cosine)) < 1e-8:
        raise ValueError("Origin latitude is too close to a pole for this tangent-plane model")
    longitude = longitude0_rad + east_m / (prime_vertical * cosine)
    return float(latitude), float(longitude), float(altitude0_m + up_m)


def isa_pressure_pa(altitude_m: float) -> float:
    """International Standard Atmosphere troposphere pressure.

    Valid as a reference model up to 11 km. Not a weather forecast.
    """
    if altitude_m > 11000.0:
        altitude_m = 11000.0
    temperature = 288.15 - 0.0065 * altitude_m
    return float(101325.0 * (temperature / 288.15) ** (9.80665 / (287.05287 * 0.0065)))


def density_from_temperature(temperature_k: float, pressure_pa: float = 101325.0) -> float:
    """Ideal-gas density at constant pressure. Dry air, R = 287.05 J/(kg·K)."""
    if temperature_k <= 1.0:
        raise ValueError("Temperature must be positive")
    return float(pressure_pa / (287.05 * temperature_k))
