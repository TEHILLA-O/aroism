"""Default X-configuration quadrotor.

Rotor order, viewed from above with +X forward and +Y left:

    FL (CCW)   FR (CW)
         \\   /
          \\ /
          / \\
         /   \\
    RL (CW)   RR (CCW)

`yaw_sign` is the sign of the reaction torque about body +Z for a positive
rotor speed. It is the opposite of the propeller's spin direction.
"""

from __future__ import annotations

from engine.config import VehicleConfig


def default_quadrotor() -> VehicleConfig:
    return VehicleConfig()
