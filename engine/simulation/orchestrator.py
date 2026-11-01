"""Closed-loop simulation orchestrator.

Physics, sensing, control, and telemetry advance on explicit simulation time.
Browser frame time never enters this loop.
"""

from __future__ import annotations

import logging
import threading
from collections import deque

import numpy as np

from engine.actuators.mixer import Mixer, rotor_forces
from engine.actuators.motors import MotorArray
from engine.battery.model import Battery
from engine.collisions.recorder import CollisionLog
from engine.config import ScenarioConfig, hover_omega
from engine.controllers.flight_controller import ControlCommand, FlightController
from engine.environment.wind import Environment
from engine.estimation.filters import StateEstimator
from engine.math.frames import euler_from_quaternion, specific_force, wrap_pi
from engine.math.quaternions import quat_to_rotation_matrix
from engine.missions.engine import MissionEngine
from engine.physics.world import PhysicsWorld
from engine.physics.worlds import BoxObstacle
from engine.scheduling import RateDivider
from engine.sensors.base import (
    GPS,
    Barometer,
    Gyroscope,
    IMUAccelerometer,
    Magnetometer,
    Rangefinder,
    SensorSuite,
)
from engine.telemetry.recorder import TelemetryRecorder

logger = logging.getLogger("aerosim.simulation")

MISSION_CODES = {
    "draft": 0,
    "validated": 1,
    "ready": 2,
    "arming": 3,
    "takeoff": 4,
    "en_route": 5,
    "holding": 6,
    "landing": 7,
    "completed": 8,
    "aborted": 9,
    "failed": 10,
}


class Simulation:
    def __init__(self, config: ScenarioConfig) -> None:
        self.config = config
        self.lock = threading.RLock()
        self.status = "initialising"
        self.sim_time = 0.0
        self.step_index = 0
        self.events: list[dict] = []
        self.physics_dt = 1.0 / config.physics_hz
        entropy = np.random.SeedSequence(int(config.seed))
        self._seeds = [int(child.generate_state(1)[0]) for child in entropy.spawn(8)]
        self.world = PhysicsWorld(config)
        self.environment = Environment(config.environment, self._seeds[0], config.faults.wind_schedule)
        trim = hover_omega(config.vehicle, self.environment.config) if config.initial_motors == "hover" else 0.0
        initial = np.full(4, trim if config.thrust_enabled else 0.0)
        self.motors = MotorArray(config.vehicle, initial)
        self.mixer = Mixer(config.vehicle)
        self.controller = FlightController(config.vehicle, config.controller, config.environment.gravity)
        self.sensors = self._build_sensors()
        state = self.world.read_state()
        self._state = state
        self.estimator = StateEstimator(config.environment.gravity, state.position, state.quaternion)
        capacity = config.vehicle.battery_capacity_wh * config.faults.battery_capacity_scale
        self.battery = Battery(capacity, config.vehicle.power_coefficient, config.vehicle.battery_reserve_fraction)
        self.collisions = CollisionLog()
        self.telemetry = TelemetryRecorder()
        radius = float(max(config.vehicle.collision_half_extents[0], config.vehicle.collision_half_extents[1]))
        self.mission = MissionEngine(config.mission, self.world.definition, radius)
        self.flight_mode = config.flight_mode
        self.position_target = np.asarray(config.position_target, dtype=np.float64).copy()
        self.yaw_target = float(config.yaw_target)
        self.velocity_target = np.zeros(3)
        self.velocity_yaw_rate = 0.0
        self.manual_velocity_body = np.zeros(3)
        self.manual_yaw_rate = 0.0
        self.rate_command = np.zeros(3)
        self.collective_command = config.vehicle.mass * config.environment.gravity
        self.direct_actuator = False
        self.health = np.asarray(config.faults.motor_health, dtype=np.float64)
        self._command_queue: deque[np.ndarray] = deque()
        self._last_control = -1.0
        self._last_estimate = -1.0
        self._wind = np.zeros(3)
        self._range_down: float | None = None
        self._range_forward: float | None = None
        self._landing = config.flight_mode == "land"
        self._land_z = float(state.position[2])
        self._land_xy = state.position[:2].copy()
        self._suppress_motors = False
        self._touchdown = False
        self._obstacle_spawned = False
        self._tilt_timer = 0.0
        self.last_output = None
        self.last_thrust = np.zeros(4)
        self.last_torque = np.zeros(3)
        self.last_drag = np.zeros(3)
        self.last_total_thrust = 0.0
        self._schedulers = {
            "control": RateDivider(config.control_hz),
            "telemetry": RateDivider(config.telemetry_hz),
            "imu": RateDivider(config.sensors.imu.hz),
            "gyro": RateDivider(config.sensors.gyro.hz),
            "gps": RateDivider(config.sensors.gps.hz),
            "barometer": RateDivider(config.sensors.barometer.hz),
            "magnetometer": RateDivider(config.sensors.magnetometer.hz),
            "range": RateDivider(config.sensors.rangefinder.hz),
            "estimator": RateDivider(config.sensors.estimator_hz),
        }
        if config.flight_mode == "mission":
            self.mission.validate(state.position)
            if self.mission.state == "ready":
                self.mission.arm(0.0, state.position, self.yaw_target)
                self._event("mission", "Mission armed")
            else:
                self._event("mission", self.mission.status.reason)
        self.status = "ready"
        self._record_row(state)

    def _build_sensors(self) -> SensorSuite:
        faults = self.config.faults
        sensors = self.config.sensors
        accel = IMUAccelerometer(sensors.imu, self._seeds[1])
        gyro = Gyroscope(sensors.gyro, self._seeds[2])
        accel.bias = accel.bias + np.asarray(faults.imu_accel_bias, dtype=np.float64)
        gyro.bias = gyro.bias + np.asarray(faults.imu_gyro_bias, dtype=np.float64)
        gps = GPS(sensors.gps, self._seeds[3], mode=faults.gps_mode)
        baro = Barometer(sensors.barometer, self._seeds[4])
        mag = Magnetometer(sensors.magnetometer, self._seeds[5], np.asarray(sensors.magnetic_field_ut))
        down = Rangefinder(sensors.rangefinder, self._seeds[6], "down")
        forward = Rangefinder(sensors.rangefinder, self._seeds[7], "forward")
        return SensorSuite(accel, gyro, gps, baro, mag, down, forward)

    def _event(self, kind: str, message: str) -> None:
        self.events.append({"time": self.sim_time, "type": kind, "message": message})

    def close(self) -> None:
        if getattr(self, "world", None) is not None:
            self.world.close()

    def __enter__(self) -> Simulation:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def run(self, duration: float | None = None, realtime: bool = False) -> dict:
        import time

        end = self.config.duration_s if duration is None else duration
        if end is None:
            raise ValueError("A headless run needs a duration")
        self.status = "running"
        deadline = self.sim_time + end
        next_wall = time.perf_counter()
        try:
            while self.sim_time < deadline - 1e-12:
                self.step_once()
                if self.status in {"failed", "stopped"}:
                    break
                if (
                    self.flight_mode == "mission"
                    and self.mission.state in {"completed", "failed", "aborted"}
                    and self._touchdown
                ):
                    break
                if realtime:
                    next_wall += self.physics_dt
                    pause = next_wall - time.perf_counter()
                    if pause > 0:
                        time.sleep(pause)
                    else:
                        next_wall = time.perf_counter()
        except Exception:
            self.status = "failed"
            logger.exception("Simulation failed")
            raise
        if self.status == "running":
            self.status = "completed"
        return self.result()

    def step_once(self) -> None:
        with self.lock:
            if self.status not in {"ready", "running"}:
                return
            self._step()

    def _step(self) -> None:
        config = self.config
        state = self._state
        self._wind = self.environment.update(self.sim_time, self.physics_dt, float(state.position[2]))
        # Rays are a sensor, so they run when the rangefinder is due rather than
        # on every physics step. Peeking avoids consuming the sensor's schedule.
        if self.sim_time + 1e-10 >= self._schedulers["range"].next_time:
            self._cast_ranges(state.position, state.quaternion)
        truth = self._truth(state)
        self._sample_sensors(truth)
        self._update_estimator()
        self._maybe_spawn_obstacle()
        if self._schedulers["control"].due(self.sim_time):
            control_dt = self.physics_dt if self._last_control < 0 else max(self.sim_time - self._last_control, self.physics_dt)
            if self._last_control < 0:
                control_dt = 1.0 / config.control_hz
            self._last_control = self.sim_time
            self._control(state, control_dt)
        if self._schedulers["telemetry"].due(self.sim_time) and self.step_index > 0:
            self._record_row(state)
        self.motors.step(self.physics_dt)
        self._apply_physics(state)
        self.world.step()
        self.battery.step(self.motors.omega, self.physics_dt)
        self.sim_time += self.physics_dt
        self.step_index += 1
        landed_state = self.world.read_state(commit_kinematics=True)
        self._state = landed_state
        fresh = self.collisions.observe(self.world.contacts(), landed_state.linear_velocity, self.sim_time)
        for event in fresh:
            self._event("collision", f"Contact with {event['object']}")
            if (
                event["object"] != "ground"
                and event["normal_force_n"] > 2.0
                and self.mission.state not in {"landing", "completed", "draft", "ready"}
            ):
                self.mission.fail(f"collision with {event['object']}")
                self._event("mission", self.mission.status.reason)
        self._check_touchdown(landed_state)

    def _cast_ranges(self, position: np.ndarray, quaternion: np.ndarray) -> None:
        rotation = quat_to_rotation_matrix(quaternion)
        half = np.asarray(self.config.vehicle.collision_half_extents, dtype=np.float64)
        down = rotation @ np.array([0.0, 0.0, -1.0])
        forward = rotation @ np.array([1.0, 0.0, 0.0])
        start_down = position + down * (half[2] + 0.04)
        start_forward = position + forward * (half[0] + 0.04)
        span = self.config.sensors.rangefinder.saturation or 20.0
        hit_down = self.world.raycast(start_down, start_down + down * span)
        hit_forward = self.world.raycast(start_forward, start_forward + forward * span)
        self._range_down = None if hit_down is None else float(np.linalg.norm(np.asarray(hit_down["position"]) - position))
        self._range_forward = (
            None if hit_forward is None else float(np.linalg.norm(np.asarray(hit_forward["position"]) - position))
        )

    def _truth(self, state) -> dict:
        return {
            "position": state.position,
            "quaternion": state.quaternion,
            "angular_velocity_body": state.angular_velocity_body,
            "specific_force": specific_force(
                state.acceleration_world,
                state.quaternion,
                self.config.environment.gravity,
            ),
            "range_down": self._range_down,
            "range_forward": self._range_forward,
        }

    def _sample_sensors(self, truth: dict) -> None:
        pairs = (
            ("imu", self.sensors.accelerometer, self.config.sensors.imu.hz),
            ("gyro", self.sensors.gyroscope, self.config.sensors.gyro.hz),
            ("gps", self.sensors.gps, self.config.sensors.gps.hz),
            ("barometer", self.sensors.barometer, self.config.sensors.barometer.hz),
            ("magnetometer", self.sensors.magnetometer, self.config.sensors.magnetometer.hz),
            ("range", self.sensors.range_down, self.config.sensors.rangefinder.hz),
        )
        for name, sensor, rate in pairs:
            if self._schedulers[name].due(self.sim_time):
                sample = sensor.sample(truth, self.sim_time, 1.0 / rate)
                self.sensors.record(sensor, sample)
                if name == "range":
                    forward = self.sensors.range_forward.sample(truth, self.sim_time, 1.0 / rate)
                    self.sensors.record(self.sensors.range_forward, forward)

    def _update_estimator(self) -> None:
        if not self._schedulers["estimator"].due(self.sim_time):
            return
        dt = 1.0 / self.config.sensors.estimator_hz if self._last_estimate < 0 else max(
            self.sim_time - self._last_estimate,
            self.physics_dt,
        )
        self._last_estimate = self.sim_time
        accel = self.sensors.accelerometer.latest.delivered
        gyro = self.sensors.gyroscope.latest.delivered
        self.estimator.predict(accel, gyro, dt)
        if self.sensors.gps.latest.time == self.sim_time and self.sensors.gps.latest.status in {"ok", "unavailable"}:
            self.estimator.update_gps(self.sensors.gps.latest.delivered)
        if self.sensors.barometer.latest.time == self.sim_time and self.sensors.barometer.latest.delivered is not None:
            self.estimator.update_barometer(self.sensors.barometer.latest.delivered)

    def _control(self, state, dt: float) -> None:
        self._safety(state, dt)
        feedback_position = state.position
        feedback_velocity = state.linear_velocity
        feedback_quaternion = state.quaternion
        feedback_omega = state.angular_velocity_body
        if self.config.controller.state_source == "estimated":
            feedback_position = self.estimator.position
            feedback_velocity = self.estimator.velocity
            feedback_quaternion = self.estimator.quaternion
            feedback_omega = self.estimator.omega
        if self._suppress_motors or self.direct_actuator:
            if self._suppress_motors:
                self.motors.set_commands(np.zeros(4))
            return
        if self.flight_mode == "rate":
            torque = np.array([0.16, 0.16, 0.08]) * (self.rate_command - feedback_omega)
            omega_cmd = self.mixer.mix(self.collective_command, torque, self.environment.config.density_ratio())
            self.motors.set_commands(omega_cmd)
            return
        command = self._command(state, dt)
        output = self.controller.update(
            position=feedback_position,
            quaternion=feedback_quaternion,
            velocity=feedback_velocity,
            omega_body=feedback_omega,
            command=command,
            dt=dt,
            integrate=not self.mixer.saturated,
        )
        self.last_output = output
        omega_cmd = self.mixer.mix(output.thrust, output.torque, self.environment.config.density_ratio())
        delay_steps = int(round(self.config.faults.control_latency_s / self.physics_dt))
        if delay_steps <= 0:
            self.motors.set_commands(omega_cmd)
        else:
            self._command_queue.append(omega_cmd)
            if len(self._command_queue) > delay_steps:
                self.motors.set_commands(self._command_queue.popleft())

    def _command(self, state, dt: float) -> ControlCommand:
        mode = self.flight_mode
        feedforward_v = None
        feedforward_a = None
        if mode == "mission" and self.mission.active:
            info = self.mission.update(self.sim_time, state.position, self.yaw_target)
            self.position_target = info["position"]
            self.yaw_target = float(info["yaw"])
            feedforward_v = info["velocity"]
            feedforward_a = info["acceleration"]
            if self.mission.state in {"landing", "failed"}:
                mode = "land"
            else:
                mode = "waypoint"
        if mode == "land" and not self._landing:
            self._landing = True
            self._land_z = float(state.position[2])
            self._land_xy = state.position[:2].copy()
            self._touchdown = False
            self._suppress_motors = False
        if mode == "manual":
            self.yaw_target = wrap_pi(self.yaw_target + self.manual_yaw_rate * dt)
            yaw = self.yaw_target
            forward = np.array([np.cos(yaw), np.sin(yaw), 0.0])
            left = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
            body = self.manual_velocity_body
            velocity = forward * body[0] + left * body[1] + np.array([0.0, 0.0, body[2]])
            limit = self.config.mission.safety.max_speed
            velocity = np.clip(velocity, -limit, limit)
            return ControlCommand("manual", velocity=velocity, yaw=self.yaw_target)
        if mode == "land":
            self._land_z = max(0.04, self._land_z - 0.4 * dt)
            self.position_target = np.array([float(self._land_xy[0]), float(self._land_xy[1]), self._land_z])
            return ControlCommand("land", position=self.position_target.copy(), yaw=self.yaw_target)
        if mode == "velocity":
            self.yaw_target = wrap_pi(self.yaw_target + self.velocity_yaw_rate * dt)
            return ControlCommand("velocity", velocity=self.velocity_target.copy(), yaw=self.yaw_target)
        return ControlCommand(
            "position_hold" if mode == "position_hold" else mode,
            position=self.position_target.copy(),
            yaw=self.yaw_target,
            velocity_feedforward=feedforward_v,
            acceleration_feedforward=feedforward_a,
        )

    def _safety(self, state, dt: float) -> None:
        if not self.mission.active:
            return
        safety = self.config.mission.safety
        bounds_min = np.asarray(self.world.definition.bounds_min)
        bounds_max = np.asarray(self.world.definition.bounds_max)
        position = state.position
        if np.any(position < bounds_min - 0.2) or np.any(position > bounds_max + 0.2) or position[2] > safety.max_altitude:
            self.mission.fail("vehicle left the flight boundary")
            self._event("mission", self.mission.status.reason)
        roll, pitch, _yaw = euler_from_quaternion(state.quaternion)
        if max(abs(roll), abs(pitch)) > safety.max_tilt_rad:
            self._tilt_timer += dt
            if self._tilt_timer > 0.6:
                self.mission.fail("attitude exceeded the simulated safety limit")
                self._event("mission", self.mission.status.reason)
        else:
            self._tilt_timer = 0.0
        if self.battery.low and self.mission.state in {"en_route", "holding", "takeoff"}:
            self.mission.abort("battery reserve reached")
            self._event("mission", self.mission.status.reason)
            self.flight_mode = "mission"
        if self.config.controller.state_source == "estimated":
            uncertainty = float(np.linalg.norm(self.estimator.snapshot()["position_std"]))
            if uncertainty > safety.max_position_uncertainty and self.mission.state == "en_route":
                self.mission.abort("navigation uncertainty is too high for this simulated mission")
                self._event("mission", self.mission.status.reason)

    def _apply_physics(self, state) -> None:
        vehicle = self.config.vehicle
        if self.config.thrust_enabled and not self._suppress_motors:
            total, torque, per_rotor = rotor_forces(
                self.motors.omega,
                vehicle,
                self.health,
                self.environment.config.density_ratio(),
            )
        else:
            total, torque, per_rotor = 0.0, np.zeros(3), np.zeros(4)
        if self.config.drag_enabled:
            drag = self.environment.drag_force(
                state.quaternion,
                state.linear_velocity,
                self._wind,
                np.asarray(vehicle.drag_coefficient),
                np.asarray(vehicle.drag_area),
            )
            rotational = -np.asarray(vehicle.rotational_drag) * state.angular_velocity_body
        else:
            drag = np.zeros(3)
            rotational = np.zeros(3)
        self.last_total_thrust = total
        self.last_thrust = per_rotor
        self.last_torque = torque
        self.last_drag = drag
        self.world.apply(drag, torque + rotational, np.array([0.0, 0.0, total]), state.quaternion)

    def _check_touchdown(self, state) -> None:
        if not self._landing:
            return
        close = state.position[2] < 0.4 and (
            state.in_contact or (self._range_down is not None and self._range_down < 0.18)
        )
        if close:
            self._suppress_motors = True
            self.motors.set_commands(np.zeros(4))
            if not self._touchdown:
                self._touchdown = True
                self._event("mission", "Touchdown")
                if self.mission.state == "landing":
                    self.mission.mark_landed()

    def _maybe_spawn_obstacle(self) -> None:
        spec = self.config.faults.unexpected_obstacle
        if not spec or self._obstacle_spawned or self.sim_time < float(spec.get("time_s", 0.0)):
            return
        obstacle = BoxObstacle(
            name=str(spec.get("name", "intruder")),
            center=list(spec.get("center", [1.0, 0.0, 1.0])),
            half_extents=list(spec.get("half_extents", [0.4, 0.4, 1.0])),
        )
        self.world.add_obstacle(obstacle)
        self._obstacle_spawned = True
        self._event("environment", f"Obstacle added: {obstacle.name}")
        if self.mission.active:
            self.mission.replan(self.sim_time, self.world.read_state().position, self.yaw_target, "unexpected obstacle")

    def _record_row(self, state) -> None:
        roll, pitch, yaw = euler_from_quaternion(state.quaternion)
        estimate = self.estimator.snapshot()
        output = self.last_output
        gps = self.sensors.gps.latest
        accel = self.sensors.accelerometer.latest
        row = {
            "time": self.sim_time,
            "x": float(state.position[0]),
            "y": float(state.position[1]),
            "z": float(state.position[2]),
            "qx": float(state.quaternion[0]),
            "qy": float(state.quaternion[1]),
            "qz": float(state.quaternion[2]),
            "qw": float(state.quaternion[3]),
            "roll": float(roll),
            "pitch": float(pitch),
            "yaw": float(yaw),
            "vx": float(state.linear_velocity[0]),
            "vy": float(state.linear_velocity[1]),
            "vz": float(state.linear_velocity[2]),
            "wx": float(state.angular_velocity_body[0]),
            "wy": float(state.angular_velocity_body[1]),
            "wz": float(state.angular_velocity_body[2]),
            "thrust": float(self.last_total_thrust),
            "torque_x": float(self.last_torque[0]),
            "torque_y": float(self.last_torque[1]),
            "torque_z": float(self.last_torque[2]),
            "drag_x": float(self.last_drag[0]),
            "drag_y": float(self.last_drag[1]),
            "drag_z": float(self.last_drag[2]),
            "wind_x": float(self._wind[0]),
            "wind_y": float(self._wind[1]),
            "wind_z": float(self._wind[2]),
            "battery_soc": self.battery.state_of_charge,
            "power_w": self.battery.power_w,
            "mission_code": float(MISSION_CODES.get(self.mission.state, -1)),
            "ex": 0.0 if output is None else float(output.position_error[0]),
            "ey": 0.0 if output is None else float(output.position_error[1]),
            "ez": 0.0 if output is None else float(output.position_error[2]),
            "est_x": float(estimate["position"][0]),
            "est_y": float(estimate["position"][1]),
            "est_z": float(estimate["position"][2]),
            "gps_x": 0.0 if gps.delivered is None else float(gps.delivered[0]),
            "gps_y": 0.0 if gps.delivered is None else float(gps.delivered[1]),
            "gps_z": 0.0 if gps.delivered is None else float(gps.delivered[2]),
            "accel_z": 0.0 if accel.ideal is None else float(accel.ideal[2]),
        }
        for index, speed in enumerate(self.motors.omega):
            row[f"omega_{index}"] = float(speed)
            row[f"rotor_thrust_{index}"] = float(self.last_thrust[index])
        self.telemetry.record(row)

    def snapshot(self) -> dict:
        with self.lock:
            state = self.world.read_state()
            roll, pitch, yaw = euler_from_quaternion(state.quaternion)
            estimate = self.estimator.snapshot()
            return {
                "simulation_status": self.status,
                "sim_time": self.sim_time,
                "step_index": self.step_index,
                "flight_mode": self.flight_mode,
                "mission_state": self.mission.state,
                "mission_reason": self.mission.status.reason,
                "position": state.position.tolist(),
                "quaternion": state.quaternion.tolist(),
                "linear_velocity": state.linear_velocity.tolist(),
                "angular_velocity_body": state.angular_velocity_body.tolist(),
                "euler_rpy": [float(roll), float(pitch), float(yaw)],
                "rotor_omega": self.motors.omega.tolist(),
                "rotor_rpm": self.motors.rpm().tolist(),
                "rotor_spin": [rotor.spin_sign for rotor in self.config.vehicle.rotors],
                "rotor_positions": self.config.vehicle.rotor_positions().tolist(),
                "rotor_thrust": self.last_thrust.tolist(),
                "thrust_total": self.last_total_thrust,
                "torque_body": self.last_torque.tolist(),
                "drag_world": self.last_drag.tolist(),
                "gravity_world": [0.0, 0.0, -self.config.vehicle.mass * self.config.environment.gravity],
                "wind_velocity": self._wind.tolist(),
                "battery": self.battery.snapshot(),
                "position_target": self.position_target.tolist(),
                "yaw_target": self.yaw_target,
                "estimated": estimate,
                "sensors": {
                    sensor.name: {
                        "status": sensor.get_status(),
                        "ideal": None if sensor.latest.ideal is None else sensor.latest.ideal.tolist(),
                        "noisy": None if sensor.latest.noisy is None else sensor.latest.noisy.tolist(),
                        "delivered": None if sensor.latest.delivered is None else sensor.latest.delivered.tolist(),
                        "units": sensor.units,
                    }
                    for sensor in self.sensors.all_sensors()
                },
                "planned_path": self.mission.status.path,
                "collisions": self.collisions.count,
                "world": self.world.definition.to_dict(),
                "vehicle_name": self.config.vehicle.name,
                "scenario_id": self.config.scenario_id,
                "seed": self.config.seed,
                "saturated": self.mixer.saturated,
                "in_contact": state.in_contact,
                "range_down": self._range_down,
                "range_forward": self._range_forward,
                "air_density": self.environment.config.air_density,
                "events": self.events[-12:],
            }

    def set_mode(self, mode: str, position: list[float] | None = None, yaw: float | None = None) -> None:
        with self.lock:
            self.flight_mode = mode
            self.controller.reset()
            self._suppress_motors = False
            self._touchdown = False
            if position is not None:
                self.position_target = np.asarray(position, dtype=np.float64)
            if yaw is not None:
                self.yaw_target = float(yaw)
            if mode == "land":
                state = self.world.read_state()
                self._landing = True
                self._land_z = float(state.position[2])
                self._land_xy = state.position[:2].copy()
                self._touchdown = False
                self._suppress_motors = False
            else:
                self._landing = False
            if mode == "mission" and self.mission.state in {"ready", "validated", "draft"}:
                state = self.world.read_state()
                if self.mission.state == "draft":
                    self.mission.validate(state.position)
                if self.mission.state == "ready":
                    self.mission.arm(self.sim_time, state.position, self.yaw_target)
            self._event("mode", f"Flight mode set to {mode}")

    def set_manual(self, forward: float, left: float, up: float, yaw_rate: float) -> None:
        with self.lock:
            self.flight_mode = "manual"
            self.direct_actuator = False
            self._landing = False
            self._suppress_motors = False
            limit = self.config.mission.safety.max_speed
            self.manual_velocity_body[:] = np.clip([forward, left, up], -limit, limit)
            self.manual_yaw_rate = float(np.clip(yaw_rate, -1.5, 1.5))

    def set_velocity_target(self, velocity: list[float], yaw_rate: float = 0.0) -> None:
        with self.lock:
            self.flight_mode = "velocity"
            self.direct_actuator = False
            self._suppress_motors = False
            self.velocity_target = np.asarray(velocity, dtype=np.float64)
            self.velocity_yaw_rate = float(yaw_rate)

    def set_rate_command(self, rates: list[float], collective: float) -> None:
        with self.lock:
            self.flight_mode = "rate"
            self.direct_actuator = False
            self._suppress_motors = False
            self.rate_command = np.asarray(rates, dtype=np.float64)
            self.collective_command = float(max(collective, 0.0))

    def set_direct_motors(self, normalised: list[float]) -> None:
        with self.lock:
            self.direct_actuator = True
            self.flight_mode = "manual"
            speeds = np.clip(np.asarray(normalised, dtype=np.float64), 0.0, 1.0)
            self.motors.set_commands(speeds * self.config.vehicle.max_rotor_speed)

    def set_wind(self, velocity: list[float], gust_sigma: float | None = None, turbulence: float | None = None) -> None:
        with self.lock:
            self.environment.set_wind(velocity, gust_sigma, turbulence)
            self._event("environment", f"Wind velocity set to {velocity}")

    def set_sensor(self, name: str, **changes: float | list[float]) -> None:
        with self.lock:
            mapping = {sensor.name: sensor for sensor in self.sensors.all_sensors()}
            if name not in mapping:
                raise KeyError(name)
            mapping[name].configure(**changes)
            self._event("sensor", f"{name} reconfigured")

    def set_motor_health(self, health: list[float]) -> None:
        with self.lock:
            self.health = np.asarray(health, dtype=np.float64)
            self._event("fault", f"Motor health set to {health}")

    def set_vehicle_mass(self, mass: float) -> None:
        import pybullet as p

        if mass <= 0.0:
            raise ValueError("Mass must be positive")
        with self.lock:
            self.config.vehicle.mass = mass
            self.controller.vehicle = self.config.vehicle
            p.changeDynamics(self.world.body_id, -1, mass=mass, physicsClientId=self.world.client_id)
            self._event("vehicle", f"Mass set to {mass} kg")

    def metrics(self) -> dict:
        error = np.column_stack(
            [self.telemetry.array("ex"), self.telemetry.array("ey"), self.telemetry.array("ez")]
        ) if len(self.telemetry) else np.zeros((0, 3))
        if len(error):
            norms = np.linalg.norm(error, axis=1)
            rmse = float(np.sqrt(np.mean(norms**2)))
            max_error = float(np.max(norms))
        else:
            norms = np.zeros(0)
            rmse = 0.0
            max_error = 0.0
        roll = self.telemetry.array("roll")
        pitch = self.telemetry.array("pitch")
        tilt = np.hypot(roll, pitch) if len(roll) else np.zeros(0)
        times = self.telemetry.array("time")
        settling = None
        threshold = 0.25
        if len(norms):
            for index, moment in enumerate(times):
                if np.all(norms[index:] < threshold):
                    settling = float(moment)
                    break
        altitude = self.telemetry.array("z")
        horizontal = np.hypot(self.telemetry.array("x"), self.telemetry.array("y")) if len(times) else np.zeros(0)
        success = self.mission.state == "completed" if self.flight_mode == "mission" else self.status in {"completed", "ready", "paused", "running"}
        return {
            "position_rmse_m": rmse,
            "max_position_error_m": max_error,
            "max_tilt_rad": float(np.max(tilt)) if len(tilt) else 0.0,
            "settling_time_s": settling,
            "final_altitude_m": float(altitude[-1]) if len(altitude) else None,
            "max_horizontal_m": float(np.max(horizontal)) if len(horizontal) else 0.0,
            "energy_j": self.battery.used_j,
            "mean_power_w": float(np.mean(self.telemetry.array("power_w"))) if len(self.telemetry) else 0.0,
            "collision_count": self.collisions.count,
            "saturation_events": self.controller.saturation_events,
            "mission_state": self.mission.state,
            "mission_reason": self.mission.status.reason,
            "mission_completed": self.mission.state == "completed",
            "success": bool(success and self.mission.state != "failed"),
            "duration_s": self.sim_time,
            "final_position": None
            if not len(self.telemetry)
            else [
                float(self.telemetry.array("x")[-1]),
                float(self.telemetry.array("y")[-1]),
                float(self.telemetry.array("z")[-1]),
            ],
        }

    def result(self) -> dict:
        return {
            "metadata": self.config.metadata(),
            "metrics": self.metrics(),
            "events": self.events,
            "mission": {
                "state": self.mission.state,
                "reason": self.mission.status.reason,
                "path": self.mission.status.path,
                "replans": self.mission.status.replan_reasons,
                "warnings": self.mission.status.warnings,
            },
            "status": self.status,
        }
