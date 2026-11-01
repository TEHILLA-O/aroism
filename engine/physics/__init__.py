"""Physics package.

World geometry can be imported without PyBullet. The rigid-body client is
loaded only when a simulation actually needs it, so planners and tests that
only need obstacle bounds stay headless-library-free at import time.
"""

from engine.physics.worlds import build_world, list_worlds

__all__ = ["PhysicsWorld", "build_world", "list_worlds"]


def __getattr__(name: str):
    if name == "PhysicsWorld":
        from engine.physics.world import PhysicsWorld

        return PhysicsWorld
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
