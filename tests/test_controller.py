"""PID limits and the attitude error sign."""

from __future__ import annotations

import numpy as np

from engine.controllers.pid import PID
from engine.math.frames import attitude_error, rotation_matrix_from_euler


def test_pid_respects_output_and_integrator_limits():
    pid = PID(2.0, 5.0, 0.0, output_limit=1.0, integrator_limit=0.2)
    for _ in range(50):
        output = pid.update(1.0, 0.01)
    assert abs(output) <= 1.0 + 1e-9
    assert abs(pid.integral) <= 0.2 + 1e-9


def test_positive_roll_error_requests_a_restoring_negative_torque():
    actual = rotation_matrix_from_euler(0.25, 0.0, 0.0)
    desired = np.eye(3)
    error = attitude_error(actual, desired)
    torque = -np.array([5.0, 5.0, 2.0]) * error
    assert error[0] > 0.0
    assert torque[0] < 0.0
