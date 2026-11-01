"""Time-parameterised trajectories with speed and acceleration limits.

A collision-free polyline is not flown by teleporting between vertices.
Each segment gets a trapezoidal speed profile.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class TrajectorySample:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    heading: float
    complete: bool
    distance: float


@dataclass
class _Segment:
    start: np.ndarray
    direction: np.ndarray
    length: float
    duration: float
    v0: float
    v_peak: float
    v1: float
    t_up: float
    t_hold: float
    t_down: float
    feasible: bool


class Trajectory:
    def __init__(self, points: list[list[float]] | np.ndarray, cruise_speed: float, max_acceleration: float) -> None:
        raw = [np.asarray(point, dtype=np.float64).reshape(3) for point in points]
        compact = [raw[0]]
        for point in raw[1:]:
            if float(np.linalg.norm(point - compact[-1])) > 1e-3:
                compact.append(point)
        self.points = compact
        self.cruise_speed = max(float(cruise_speed), 0.2)
        self.max_acceleration = max(float(max_acceleration), 0.1)
        self.warnings: list[str] = []
        self.segments = self._build()
        self.duration = float(sum(segment.duration for segment in self.segments))
        self.length = float(sum(segment.length for segment in self.segments))

    def _build(self) -> list[_Segment]:
        if len(self.points) < 2:
            return []
        speeds = [self.cruise_speed for _ in self.points]
        speeds[0] = 0.0
        speeds[-1] = 0.0
        for index in range(1, len(self.points) - 1):
            incoming = self.points[index] - self.points[index - 1]
            outgoing = self.points[index + 1] - self.points[index]
            denom = float(np.linalg.norm(incoming) * np.linalg.norm(outgoing))
            if denom < 1e-8:
                continue
            cosine = float(np.clip(np.dot(incoming, outgoing) / denom, -1.0, 1.0))
            turn = float(np.arccos(cosine))
            speeds[index] = self.cruise_speed * max(0.25, 1.0 - turn / np.pi)
        segments = []
        for index in range(len(self.points) - 1):
            segments.append(self._segment(self.points[index], self.points[index + 1], speeds[index], speeds[index + 1]))
        return segments

    def _segment(self, start: np.ndarray, end: np.ndarray, v0: float, v1: float) -> _Segment:
        delta = end - start
        length = float(np.linalg.norm(delta))
        direction = delta / length
        accel = self.max_acceleration
        cruise = self.cruise_speed
        v0 = float(np.clip(v0, 0.0, cruise))
        v1 = float(np.clip(v1, 0.0, cruise))
        minimum = abs(v1**2 - v0**2) / (2.0 * accel)
        feasible = True
        if length + 1e-6 < minimum:
            feasible = False
            self.warnings.append("segment shorter than the acceleration limit; end speed was reduced")
            if v1 > v0:
                v1 = float(np.sqrt(max(v0**2 + 2.0 * accel * length, 0.0)))
            else:
                v1 = float(np.sqrt(max(v0**2 - 2.0 * accel * length, 0.0)))
        climb = max(cruise**2 - v0**2, 0.0) / (2.0 * accel)
        descend = max(cruise**2 - v1**2, 0.0) / (2.0 * accel)
        if climb + descend <= length and cruise > 1e-6:
            hold = length - climb - descend
            t_up = max(cruise - v0, 0.0) / accel
            t_hold = hold / cruise
            t_down = max(cruise - v1, 0.0) / accel
            peak = cruise
        else:
            peak_sq = accel * length + 0.5 * (v0**2 + v1**2)
            peak = float(np.sqrt(max(peak_sq, 0.0)))
            peak = min(peak, cruise)
            t_up = abs(peak - v0) / accel
            t_down = abs(peak - v1) / accel
            t_hold = 0.0
        return _Segment(start, direction, length, t_up + t_hold + t_down, v0, peak, v1, t_up, t_hold, t_down, feasible)

    def sample(self, time: float) -> TrajectorySample:
        if not self.segments:
            point = self.points[0] if self.points else np.zeros(3)
            return TrajectorySample(point, np.zeros(3), np.zeros(3), 0.0, True, 0.0)
        if time >= self.duration:
            heading = _heading(self.segments[-1].direction)
            return TrajectorySample(self.points[-1].copy(), np.zeros(3), np.zeros(3), heading, True, self.length)
        remaining = time
        travelled = 0.0
        for segment in self.segments:
            if remaining > segment.duration:
                remaining -= segment.duration
                travelled += segment.length
                continue
            distance, speed, accel = _sample_profile(segment, remaining)
            position = segment.start + segment.direction * distance
            return TrajectorySample(
                position,
                segment.direction * speed,
                segment.direction * accel,
                _heading(segment.direction),
                False,
                travelled + distance,
            )
        last = self.segments[-1]
        return TrajectorySample(self.points[-1].copy(), np.zeros(3), np.zeros(3), _heading(last.direction), True, self.length)

    def respects_limits(self, samples: int = 50) -> bool:
        if self.duration <= 0.0:
            return True
        times = np.linspace(0.0, self.duration, samples)
        for time in times:
            sample = self.sample(float(time))
            if float(np.linalg.norm(sample.velocity)) > self.cruise_speed + 0.15:
                return False
            if float(np.linalg.norm(sample.acceleration)) > self.max_acceleration + 0.2:
                return False
        return True


def _sample_profile(segment: _Segment, time: float) -> tuple[float, float, float]:
    accel_up = (segment.v_peak - segment.v0) / segment.t_up if segment.t_up > 1e-8 else 0.0
    distance_up = segment.v0 * segment.t_up + 0.5 * accel_up * segment.t_up**2
    if time <= segment.t_up:
        speed = segment.v0 + accel_up * time
        distance = segment.v0 * time + 0.5 * accel_up * time**2
        return float(distance), float(speed), float(accel_up)
    if time <= segment.t_up + segment.t_hold:
        hold_t = time - segment.t_up
        return float(distance_up + segment.v_peak * hold_t), float(segment.v_peak), 0.0
    accel_down = (segment.v1 - segment.v_peak) / segment.t_down if segment.t_down > 1e-8 else 0.0
    down_t = time - segment.t_up - segment.t_hold
    speed = segment.v_peak + accel_down * down_t
    distance = (
        distance_up
        + segment.v_peak * segment.t_hold
        + segment.v_peak * down_t
        + 0.5 * accel_down * down_t**2
    )
    return float(distance), float(max(speed, 0.0)), float(accel_down)


def _heading(direction: np.ndarray) -> float:
    return float(np.arctan2(direction[1], direction[0]))
