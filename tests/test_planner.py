"""Route planning and trajectory limits."""

from __future__ import annotations

import numpy as np

from engine.navigation.planner import plan_path, segment_is_clear
from engine.navigation.trajectory import Trajectory
from engine.physics.worlds import BoxObstacle, WorldDefinition


def _world() -> WorldDefinition:
    return WorldDefinition(
        name="fixture",
        description="planner fixture",
        bounds_min=[-20, -20, 0],
        bounds_max=[20, 20, 20],
        obstacles=[BoxObstacle("wall", [0.0, 0.0, 2.0], [1.0, 6.0, 2.0])],
    )


def test_direct_path_rejects_a_blocked_segment():
    world = _world()
    result = plan_path(np.array([-5.0, 0.0, 2.0]), np.array([5.0, 0.0, 2.0]), world, clearance=0.5, method="direct")
    assert result.success is False
    assert "obstacle" in result.reason


def test_astar_routes_around_the_wall():
    world = _world()
    result = plan_path(np.array([-5.0, 0.0, 2.0]), np.array([5.0, 0.0, 2.0]), world, clearance=0.5, method="astar")
    assert result.success, result.reason
    path = np.asarray(result.path)
    assert np.linalg.norm(path[0] - np.array([-5.0, 0.0, 2.0])) < 0.2
    assert np.linalg.norm(path[-1] - np.array([5.0, 0.0, 2.0])) < 0.2
    for start, end in zip(path[:-1], path[1:]):
        assert segment_is_clear(start, end, world, 0.4)


def test_full_width_wall_reports_failure():
    world = WorldDefinition(
        name="blocked",
        description="wall spans the flight volume",
        bounds_min=[-8, -8, 0],
        bounds_max=[8, 8, 8],
        obstacles=[BoxObstacle("barrier", [0, 0, 4], [8, 0.4, 4])],
    )
    result = plan_path(np.array([0.0, -4.0, 2.0]), np.array([0.0, 4.0, 2.0]), world, clearance=0.3, method="astar")
    assert result.success is False
    assert result.reason


def test_trajectory_respects_speed_and_acceleration_and_reaches_the_end():
    trajectory = Trajectory([[0, 0, 1], [6, 0, 1], [6, 4, 1.5]], cruise_speed=2.0, max_acceleration=1.5)
    assert trajectory.respects_limits(80)
    finished = trajectory.sample(trajectory.duration + 0.1)
    assert finished.complete
    assert np.allclose(finished.position, [6, 4, 1.5], atol=1e-6)
    midpoint = trajectory.sample(trajectory.duration * 0.5)
    assert float(np.linalg.norm(midpoint.velocity)) <= 2.15
