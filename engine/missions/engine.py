"""Mission state machine.

Transitions are explicit. The vehicle is never moved by assigning a waypoint
as its position; the mission only publishes setpoints for the flight controller.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from engine.config import MissionConfig
from engine.navigation.planner import PlanResult, plan_path
from engine.navigation.trajectory import Trajectory
from engine.physics.worlds import WorldDefinition

ALLOWED = {
    "draft": {"validated", "failed"},
    "validated": {"ready", "failed"},
    "ready": {"arming", "failed"},
    "arming": {"takeoff", "en_route", "landing", "failed", "aborted"},
    "takeoff": {"en_route", "holding", "landing", "failed", "aborted"},
    "en_route": {"holding", "landing", "en_route", "failed", "aborted", "completed"},
    "holding": {"en_route", "landing", "takeoff", "failed", "aborted", "completed"},
    "landing": {"completed", "failed", "aborted"},
    "completed": set(),
    "aborted": {"landing", "failed", "completed"},
    "failed": set(),
}


@dataclass
class MissionStatus:
    state: str = "draft"
    reason: str = ""
    command_index: int = 0
    path: list[list[float]] = field(default_factory=list)
    replan_reasons: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


class MissionEngine:
    def __init__(self, config: MissionConfig, world: WorldDefinition, vehicle_radius: float) -> None:
        self.config = config
        self.world = world
        self.clearance = config.clearance + vehicle_radius
        self.status = MissionStatus()
        self.trajectory: Trajectory | None = None
        self.trajectory_started = 0.0
        self.hold_until: float | None = None
        self.launch_position = np.zeros(3)
        self.launch_yaw = 0.0
        self.target = np.zeros(3)
        self.yaw_target = 0.0
        self._arm_until = 0.0
        self._takeoff_altitude = 1.0
        self.active = False

    @property
    def state(self) -> str:
        return self.status.state

    def transition(self, new_state: str, reason: str = "") -> None:
        if new_state not in ALLOWED.get(self.status.state, set()):
            raise RuntimeError(f"Illegal mission transition {self.status.state} -> {new_state}")
        self.status.state = new_state
        if reason:
            self.status.reason = reason

    def validate(self, start: np.ndarray) -> MissionStatus:
        self.status = MissionStatus()
        if not self.config.commands:
            self.transition("failed", "mission has no commands")
            return self.status
        cursor = np.asarray(start, dtype=np.float64).reshape(3)
        full_path = [cursor.tolist()]
        for command in self.config.commands:
            if command.command in {"hold", "heading"}:
                continue
            if command.command == "land":
                goal = cursor.copy()
                goal[2] = max(self.config.safety.min_altitude, 0.15)
            elif command.command == "rtl":
                goal = np.asarray(start, dtype=np.float64).reshape(3)
                goal[2] = max(cursor[2], 1.0)
            else:
                goal = np.asarray(command.position, dtype=np.float64).reshape(3)
                if command.command == "takeoff":
                    goal = cursor.copy()
                    goal[2] = command.position[2]
                if command.command == "altitude":
                    goal = cursor.copy()
                    goal[2] = command.position[2]
            if goal[2] > self.config.safety.max_altitude + 1e-6:
                self.transition("failed", "waypoint altitude exceeds the mission ceiling")
                return self.status
            result = plan_path(cursor, goal, self.world, self.clearance, method=self.config.planner)
            if not result.success:
                self.transition("failed", result.reason)
                return self.status
            full_path.extend(result.path[1:])
            cursor = goal.copy()
        self.status.path = full_path
        self.transition("validated", "route respects clearance and altitude limits")
        self.transition("ready", "mission is ready to arm")
        return self.status

    def arm(self, time: float, position: np.ndarray, yaw: float) -> None:
        if self.state == "draft":
            self.validate(position)
        if self.state != "ready":
            return
        self.launch_position = np.asarray(position, dtype=np.float64).copy()
        self.launch_yaw = float(yaw)
        self.target = self.launch_position.copy()
        self.yaw_target = float(yaw)
        self.active = True
        self._arm_until = time + 0.4
        self.transition("arming", "actuators arming")

    def abort(self, reason: str) -> None:
        if self.state in {"completed", "failed", "aborted"}:
            self.status.reason = reason
            return
        try:
            self.transition("aborted", reason)
        except RuntimeError:
            self.status.state = "failed"
            self.status.reason = reason
        self.active = True

    def fail(self, reason: str) -> None:
        if self.state == "failed":
            self.status.reason = reason
            return
        if self.state == "draft":
            self.transition("failed", reason)
            return
        try:
            self.transition("failed", reason)
        except RuntimeError:
            self.status.state = "failed"
            self.status.reason = reason

    def update(self, time: float, position: np.ndarray, yaw: float) -> dict:
        position = np.asarray(position, dtype=np.float64).reshape(3)
        if self.state == "arming" and time >= self._arm_until:
            self._begin_command(time, position, yaw)
        if self.state == "takeoff":
            self.target = position.copy()
            self.target[2] = self._takeoff_altitude
            if abs(position[2] - self._takeoff_altitude) < 0.18 and abs(position[2] - self.target[2]) < 0.18:
                self._advance(time, position, yaw)
        elif self.state == "en_route" and self.trajectory is not None:
            sample = self.trajectory.sample(time - self.trajectory_started)
            self.target = sample.position
            self.yaw_target = self._command_heading(sample.heading)
            if sample.complete:
                command = self._current()
                if command and command.hold_s > 0.0:
                    self.hold_until = time + command.hold_s
                    self.transition("holding", "arrived, holding")
                else:
                    self._advance(time, position, yaw)
        elif self.state == "holding":
            if self.hold_until is not None and time >= self.hold_until:
                self._advance(time, position, yaw)
        elif self.state == "aborted":
            self.target = np.array([self.launch_position[0], self.launch_position[1], max(position[2], 1.0)])
            if float(np.linalg.norm(position[:2] - self.launch_position[:2])) < 0.4:
                self.transition("landing", "return complete, landing")
        return {
            "state": self.state,
            "position": self.target.copy(),
            "yaw": self.yaw_target,
            "velocity": self._velocity_feedforward(time),
            "acceleration": self._acceleration_feedforward(time),
            "path": self.status.path,
            "reason": self.status.reason,
        }

    def _velocity_feedforward(self, time: float) -> np.ndarray:
        if self.state == "en_route" and self.trajectory is not None:
            return self.trajectory.sample(time - self.trajectory_started).velocity
        return np.zeros(3)

    def _acceleration_feedforward(self, time: float) -> np.ndarray:
        if self.state == "en_route" and self.trajectory is not None:
            return self.trajectory.sample(time - self.trajectory_started).acceleration
        return np.zeros(3)

    def _current(self):
        if self.status.command_index >= len(self.config.commands):
            return None
        return self.config.commands[self.status.command_index]

    def _advance(self, time: float, position: np.ndarray, yaw: float) -> None:
        self.status.command_index += 1
        if self.status.command_index >= len(self.config.commands):
            if self.state != "landing":
                try:
                    self.transition("landing", "commands complete")
                except RuntimeError:
                    self.transition("completed", "commands complete")
            return
        self._begin_command(time, position, yaw)

    def _begin_command(self, time: float, position: np.ndarray, yaw: float) -> None:
        command = self._current()
        if command is None:
            if self.state not in {"landing", "completed", "failed"}:
                try:
                    self.transition("landing", "no further commands")
                except RuntimeError:
                    pass
            return
        kind = command.command
        if kind == "takeoff":
            self._takeoff_altitude = float(command.position[2])
            if self.state == "arming":
                self.transition("takeoff", "climbing")
            elif self.state != "takeoff":
                self.transition("takeoff", "climbing")
            return
        if kind == "land":
            if self.state != "landing":
                self.transition("landing", "landing command")
            return
        if kind == "hold":
            self.target = position.copy()
            self.hold_until = time + max(command.hold_s, 0.1)
            if self.state == "holding":
                return
            self.transition("holding", "hold command")
            return
        if kind == "heading":
            self.yaw_target = float(command.heading_rad if command.heading_rad is not None else command.position[2])
            self.status.command_index += 1
            self._begin_command(time, position, yaw)
            return
        if kind == "rtl":
            goal = self.launch_position.copy()
            goal[2] = max(float(position[2]), 1.0)
        elif kind == "altitude":
            goal = position.copy()
            goal[2] = float(command.position[2])
        else:
            goal = np.asarray(command.position, dtype=np.float64).reshape(3)
        result: PlanResult = plan_path(position, goal, self.world, self.clearance, method=self.config.planner)
        if not result.success:
            self.fail(result.reason)
            return
        self.trajectory = Trajectory(result.path, min(command.speed, self.config.cruise_speed, self.config.safety.max_speed), self.config.max_acceleration)
        self.status.warnings.extend(self.trajectory.warnings)
        self.trajectory_started = time
        self.status.path = result.path
        if self.state == "en_route":
            return
        if self.state == "arming":
            self.transition("en_route", "route started")
        elif self.state in {"takeoff", "holding", "ready"}:
            self.transition("en_route", "route started")

    def _command_heading(self, travel_heading: float) -> float:
        command = self._current()
        if command and command.heading_rad is not None:
            return float(command.heading_rad)
        return travel_heading

    def replan(self, time: float, position: np.ndarray, yaw: float, reason: str) -> None:
        self.status.replan_reasons.append(reason)
        if self.state not in {"en_route", "holding", "takeoff"}:
            return
        self._begin_command(time, position, yaw)

    def mark_landed(self) -> None:
        if self.state == "landing":
            self.transition("completed", "landed")
        elif self.state == "aborted":
            try:
                self.transition("landing", "abort descent")
            except RuntimeError:
                self.status.state = "failed"
