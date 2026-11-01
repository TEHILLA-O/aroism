"""Coordinate frames, quaternions, and rigid-body transforms."""

from engine.math.frames import (
    body_to_world,
    euler_from_quaternion,
    euler_from_rotation_matrix,
    gravity_vector,
    quaternion_from_euler,
    rotation_matrix_from_euler,
    specific_force,
    world_angular_velocity_to_body,
    world_to_body,
)
from engine.math.quaternions import (
    quat_conjugate,
    quat_multiply,
    quat_normalize,
    quat_to_rotation_matrix,
    rotate_vector,
    rotation_matrix_to_quat,
)

__all__ = [
    "body_to_world",
    "euler_from_quaternion",
    "euler_from_rotation_matrix",
    "gravity_vector",
    "quat_conjugate",
    "quat_multiply",
    "quat_normalize",
    "quat_to_rotation_matrix",
    "quaternion_from_euler",
    "rotate_vector",
    "rotation_matrix_from_euler",
    "rotation_matrix_to_quat",
    "specific_force",
    "world_angular_velocity_to_body",
    "world_to_body",
]
