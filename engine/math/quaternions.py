"""Quaternion utilities.

Storage convention matches PyBullet and SciPy: ``[x, y, z, w]`` with the
scalar component last. All quaternions used for rotation are normalised.
"""

from __future__ import annotations

import numpy as np

QUAT_NORM_TOLERANCE = 1e-6


def as_vec4(q: np.ndarray) -> np.ndarray:
    out = np.asarray(q, dtype=np.float64).reshape(4)
    return out


def quat_normalize(q: np.ndarray) -> np.ndarray:
    """Return a unit quaternion. The zero quaternion becomes identity."""
    vector = as_vec4(q)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0])
    return vector / norm


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    vector = as_vec4(q)
    return np.array([-vector[0], -vector[1], -vector[2], vector[3]])


def quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product ``a ⊗ b``. Applies ``b`` first, then ``a``."""
    ax, ay, az, aw = as_vec4(a)
    bx, by, bz, bw = as_vec4(b)
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def quat_to_rotation_matrix(q: np.ndarray) -> np.ndarray:
    """Active rotation matrix that maps body vectors into the world frame."""
    x, y, z, w = quat_normalize(q)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


def rotation_matrix_to_quat(rotation: np.ndarray) -> np.ndarray:
    """Shepperd's method. Returns ``[x, y, z, w]``."""
    matrix = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / scale
        x = 0.25 * scale
        y = (matrix[0, 1] + matrix[1, 0]) / scale
        z = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = np.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / scale
        x = (matrix[0, 1] + matrix[1, 0]) / scale
        y = 0.25 * scale
        z = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = np.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / scale
        x = (matrix[0, 2] + matrix[2, 0]) / scale
        y = (matrix[1, 2] + matrix[2, 1]) / scale
        z = 0.25 * scale
    return quat_normalize(np.array([x, y, z, w]))


def rotate_vector(q: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """Rotate a 3-vector by a quaternion (active, body to world if ``q`` is body orientation)."""
    return quat_to_rotation_matrix(q) @ np.asarray(vector, dtype=np.float64).reshape(3)


def integrate_quaternion(q: np.ndarray, omega_body: np.ndarray, dt: float) -> np.ndarray:
    """First-order quaternion integration with body-frame angular velocity in rad/s."""
    omega = np.asarray(omega_body, dtype=np.float64).reshape(3)
    omega_quat = np.array([omega[0], omega[1], omega[2], 0.0])
    derivative = 0.5 * quat_multiply(q, omega_quat)
    return quat_normalize(as_vec4(q) + derivative * dt)


def quaternion_angle(a: np.ndarray, b: np.ndarray) -> float:
    """Geodesic angle in radians between two orientations."""
    delta = quat_multiply(quat_conjugate(quat_normalize(a)), quat_normalize(b))
    w = float(np.clip(abs(delta[3]), 0.0, 1.0))
    return float(2.0 * np.arccos(w))
