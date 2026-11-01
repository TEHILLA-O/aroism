"""Deterministic fixed-step rate scheduling.

Events fire on the physics grid. The scheduler accumulates ideal periods, so
the long-run rate does not drift when the requested rate is not an integer
divisor of the physics rate. The maximum timing error is one physics step.
"""

from __future__ import annotations


class RateDivider:
    def __init__(self, rate_hz: float) -> None:
        if rate_hz <= 0.0:
            raise ValueError("rate_hz must be positive")
        self.rate_hz = float(rate_hz)
        self.period = 1.0 / self.rate_hz
        self.next_time = 0.0

    def due(self, sim_time: float) -> bool:
        if sim_time + 1e-10 < self.next_time:
            return False
        while sim_time + 1e-10 >= self.next_time:
            self.next_time += self.period
        return True

    def reset(self) -> None:
        self.next_time = 0.0
