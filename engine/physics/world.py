"""PyBullet world. Each instance owns a physics client id."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pybullet as p
import pybullet_data

from engine.config import ScenarioConfig
from engine.math.frames import quaternion_from_euler, world_angular_velocity_to_body
from engine.math.quaternions import quat_normalize, quat_to_rotation_matrix
from engine.physics.worlds import BoxObstacle, WorldDefinition, build_world


@dataclass
class RigidState:
    position: np.ndarray
    quaternion: np.ndarray
    linear_velocity: np.ndarray
    angular_velocity_world: np.ndarray
    angular_velocity_body: np.ndarray
    acceleration_world: np.ndarray
    in_contact: bool


class PhysicsWorld:
    def __init__(self, config: ScenarioConfig) -> None:
        self.config = config
        self.definition: WorldDefinition = build_world(config.world)
        connection = p.GUI if config.gui else p.DIRECT
        self.client_id = p.connect(connection)
        if self.client_id < 0:
            raise RuntimeError("PyBullet failed to create a physics client")
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=self.client_id)
        p.setGravity(0.0, 0.0, -config.environment.gravity, physicsClientId=self.client_id)
        p.setTimeStep(1.0 / config.physics_hz, physicsClientId=self.client_id)
        p.setRealTimeSimulation(0, physicsClientId=self.client_id)
        p.setPhysicsEngineParameter(
            # One free rigid body does not need a large contact-solver budget.
            # Raising this mostly spends time inside stepSimulation.
            numSolverIterations=20,
            fixedTimeStep=1.0 / config.physics_hz,
            physicsClientId=self.client_id,
        )
        self.ground_id = p.loadURDF("plane.urdf", physicsClientId=self.client_id)
        self.obstacle_ids: dict[int, str] = {}
        self._build_obstacles()
        self.body_id = self._create_vehicle()
        self._previous_velocity = np.asarray(config.initial_velocity, dtype=np.float64)
        self._acceleration = np.zeros(3)
        self._last_raw_contacts: tuple = ()
        self.closed = False

    def _build_obstacles(self) -> None:
        for obstacle in self.definition.obstacles:
            self._add_box(obstacle)
        if self.definition.terrain is not None:
            self._add_terrain(self.definition.terrain)

    def _add_box(self, obstacle: BoxObstacle) -> None:
        collision = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=obstacle.half_extents,
            physicsClientId=self.client_id,
        )
        visual = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=obstacle.half_extents,
            rgbaColor=obstacle.color,
            physicsClientId=self.client_id,
        )
        body = p.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=obstacle.center,
            physicsClientId=self.client_id,
        )
        self.obstacle_ids[body] = obstacle.name

    def _add_terrain(self, terrain: dict) -> None:
        heights = np.asarray(terrain["heights"], dtype=np.float64)
        rows, cols = heights.shape
        xs = np.asarray(terrain["xs"], dtype=np.float64)
        ys = np.asarray(terrain["ys"], dtype=np.float64)
        vertices: list[list[float]] = []
        for row in range(rows):
            for col in range(cols):
                vertices.append([float(xs[col]), float(ys[row]), float(heights[row, col])])
        indices: list[int] = []
        for row in range(rows - 1):
            for col in range(cols - 1):
                i00 = row * cols + col
                i10 = row * cols + col + 1
                i01 = (row + 1) * cols + col
                i11 = (row + 1) * cols + col + 1
                indices.extend([i00, i01, i11, i00, i11, i10])
        collision = p.createCollisionShape(
            p.GEOM_MESH,
            vertices=vertices,
            indices=indices,
            physicsClientId=self.client_id,
        )
        visual = p.createVisualShape(
            p.GEOM_MESH,
            vertices=vertices,
            indices=indices,
            rgbaColor=[0.32, 0.36, 0.30, 1.0],
            physicsClientId=self.client_id,
        )
        body = p.createMultiBody(
            baseMass=0.0,
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=[0.0, 0.0, 0.0],
            physicsClientId=self.client_id,
        )
        self.obstacle_ids[body] = "terrain"

    def _create_vehicle(self) -> int:
        vehicle = self.config.vehicle
        half = vehicle.collision_half_extents
        collision = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=half,
            physicsClientId=self.client_id,
        )
        visual = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=half,
            rgbaColor=[0.75, 0.78, 0.82, 1.0],
            physicsClientId=self.client_id,
        )
        quaternion = quaternion_from_euler(*self.config.initial_rpy)
        body = p.createMultiBody(
            baseMass=vehicle.mass,
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=self.config.initial_position,
            baseOrientation=quaternion.tolist(),
            physicsClientId=self.client_id,
        )
        p.changeDynamics(
            body,
            -1,
            mass=vehicle.mass,
            localInertiaDiagonal=vehicle.inertia,
            linearDamping=0.0,
            angularDamping=0.0,
            restitution=0.0,
            lateralFriction=0.9,
            physicsClientId=self.client_id,
        )
        p.resetBaseVelocity(
            body,
            linearVelocity=self.config.initial_velocity,
            angularVelocity=[0.0, 0.0, 0.0],
            physicsClientId=self.client_id,
        )
        try:
            p.changeDynamics(
                body,
                -1,
                activationState=p.ACTIVATION_STATE_DISABLE_SLEEPING,
                physicsClientId=self.client_id,
            )
        except Exception:
            # Some PyBullet builds reject this flag. A force is applied every
            # step, so the body does not rely on sleep disabling to stay awake.
            pass
        return body

    def read_state(self, *, commit_kinematics: bool = False) -> RigidState:
        position, orientation = p.getBasePositionAndOrientation(self.body_id, physicsClientId=self.client_id)
        linear, angular = p.getBaseVelocity(self.body_id, physicsClientId=self.client_id)
        quaternion = quat_normalize(np.asarray(orientation, dtype=np.float64))
        linear_velocity = np.asarray(linear, dtype=np.float64)
        angular_world = np.asarray(angular, dtype=np.float64)
        self._last_raw_contacts = p.getContactPoints(bodyA=self.body_id, physicsClientId=self.client_id)
        if commit_kinematics:
            self._acceleration = (linear_velocity - self._previous_velocity) * self.config.physics_hz
            self._previous_velocity = linear_velocity.copy()
        return RigidState(
            position=np.asarray(position, dtype=np.float64),
            quaternion=quaternion,
            linear_velocity=linear_velocity,
            angular_velocity_world=angular_world,
            angular_velocity_body=world_angular_velocity_to_body(quaternion, angular_world),
            acceleration_world=self._acceleration.copy(),
            in_contact=len(self._last_raw_contacts) > 0,
        )

    def apply(
        self,
        force_world: np.ndarray,
        torque_body: np.ndarray,
        thrust_body: np.ndarray,
        quaternion: np.ndarray | None = None,
    ) -> None:
        if quaternion is None:
            quaternion = np.asarray(
                p.getBasePositionAndOrientation(self.body_id, physicsClientId=self.client_id)[1],
                dtype=np.float64,
            )
        thrust_world = quat_to_rotation_matrix(quaternion) @ np.asarray(thrust_body, dtype=np.float64)
        total_force = np.asarray(force_world, dtype=np.float64) + thrust_world
        p.applyExternalForce(
            self.body_id,
            -1,
            total_force.tolist(),
            [0.0, 0.0, 0.0],
            p.WORLD_FRAME,
            physicsClientId=self.client_id,
        )
        torque = np.asarray(torque_body, dtype=np.float64)
        if float(torque @ torque) > 1e-16:
            p.applyExternalTorque(
                self.body_id,
                -1,
                torque.tolist(),
                p.LINK_FRAME,
                physicsClientId=self.client_id,
            )

    def step(self) -> None:
        p.stepSimulation(physicsClientId=self.client_id)

    def contacts(self) -> list[dict]:
        points = self._last_raw_contacts
        events = []
        for point in points:
            other = int(point[2])
            name = "ground" if other == self.ground_id else self.obstacle_ids.get(other, f"body-{other}")
            normal = np.asarray(point[7], dtype=np.float64)
            normal_force = float(point[9])
            events.append(
                {
                    "object": name,
                    "other_id": other,
                    "position_on_vehicle": [float(value) for value in point[5]],
                    "normal_on_other": normal.tolist(),
                    "normal_force": normal_force,
                    "distance": float(point[8]),
                }
            )
        return events

    def raycast(self, start: np.ndarray, end: np.ndarray) -> dict | None:
        hits = p.rayTest(start.tolist(), end.tolist(), physicsClientId=self.client_id)
        if not hits:
            return None
        hit_id, _link, fraction, position, normal = hits[0]
        if hit_id < 0:
            return None
        return {
            "fraction": float(fraction),
            "position": [float(value) for value in position],
            "normal": [float(value) for value in normal],
            "distance": float(np.linalg.norm(np.asarray(end) - np.asarray(start)) * fraction),
            "body": int(hit_id),
        }

    def add_obstacle(self, obstacle: BoxObstacle) -> int:
        self.definition.obstacles.append(obstacle)
        before = set(self.obstacle_ids)
        self._add_box(obstacle)
        new_ids = set(self.obstacle_ids) - before
        return int(next(iter(new_ids)))

    def close(self) -> None:
        if not self.closed:
            p.disconnect(self.client_id)
            self.closed = True
