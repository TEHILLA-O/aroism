"""PID controllers with timestep-aware integration and windup limits."""

from __future__ import annotations

import numpy as np


class PID:
    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        *,
        output_limit: float | None = None,
        integrator_limit: float | None = None,
    ) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.output_limit = output_limit
        self.integrator_limit = integrator_limit if integrator_limit is not None else output_limit
        self.integral = 0.0
        self.previous_error: float | None = None
        self.saturated = False

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = None
        self.saturated = False

    def update(self, error: float, dt: float, *, integrate: bool = True) -> float:
        if dt <= 0.0:
            derivative = 0.0
        elif self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.previous_error) / dt
        self.previous_error = error
        if integrate and self.ki != 0.0:
            self.integral += error * dt
            if self.integrator_limit is not None:
                self.integral = float(np.clip(self.integral, -self.integrator_limit, self.integrator_limit))
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.saturated = False
        if self.output_limit is not None:
            limited = float(np.clip(output, -self.output_limit, self.output_limit))
            self.saturated = limited != output
            output = limited
        return float(output)


class VectorPID:
    def __init__(
        self,
        kp: np.ndarray,
        ki: np.ndarray,
        kd: np.ndarray,
        *,
        output_limit: np.ndarray | None = None,
        integrator_limit: np.ndarray | None = None,
    ) -> None:
        kp = np.asarray(kp, dtype=np.float64)
        ki = np.asarray(ki, dtype=np.float64)
        kd = np.asarray(kd, dtype=np.float64)
        out = None if output_limit is None else np.asarray(output_limit, dtype=np.float64)
        ig = None if integrator_limit is None else np.asarray(integrator_limit, dtype=np.float64)
        self.axes = [
            PID(
                float(kp[i]),
                float(ki[i]),
                float(kd[i]),
                output_limit=None if out is None else float(out[i]),
                integrator_limit=None if ig is None else float(ig[i]),
            )
            for i in range(kp.shape[0])
        ]

    def reset(self) -> None:
        for axis in self.axes:
            axis.reset()

    def update(self, error: np.ndarray, dt: float, *, integrate: bool = True) -> np.ndarray:
        values = np.asarray(error, dtype=np.float64).reshape(len(self.axes))
        return np.array(
            [axis.update(float(values[i]), dt, integrate=integrate) for i, axis in enumerate(self.axes)]
        )

    @property
    def saturated(self) -> bool:
        return any(axis.saturated for axis in self.axes)

    def freeze_integrators(self) -> None:
        for axis in self.axes:
            axis.integral *= 0.0 if False else 1.0
            # Integrators stay at their current value when the caller skips integrate=True.
