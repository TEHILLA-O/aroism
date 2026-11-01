# Flight control

The controller is a cascade. It outputs collective thrust and a body torque. The mixer turns that wrench into four non-negative rotor speeds. Nothing in the controller writes the vehicle position.

1. Position error becomes a velocity setpoint (`P` and a limited `I`).
2. Velocity error becomes an acceleration setpoint.
3. Desired thrust acceleration is `a_cmd - g`, with `g = [0, 0, -g]`. Horizontal acceleration is limited so the tilt stays inside `max_tilt`.
4. The thrust direction and the yaw setpoint build a desired rotation matrix.
5. Attitude error uses the vee map

```
e_R = 0.5 vee(R_d^T R - R^T R_d)
τ = -K_p e_R - K_i ∫e_R - K_d ω + ω × Iω
```

A positive roll error produces a negative roll torque. That sign is unit-tested.

Integrators are clamped. When the mixer saturated on the previous cycle, the next update skips integration.

## Modes

- `manual` and `velocity`: world velocity and yaw. Manual sticks are body-forward and body-left, then rotated by yaw into the world.
- `position_hold`, `altitude_hold`, `waypoint`, `mission`: position (and trajectory feedforward when a route is active).
- `land`: the altitude setpoint descends at 0.4 m/s until contact or a short rangefinder reading, then the motors are commanded to zero.
- `rate`: body-rate tracking with an explicit collective. Used by the research environment.

State feedback can be the PyBullet state or the estimator. The scenario field is `controller.state_source`.

## What the gains are

Gains live in `ControllerGains` and are a tuning for this 1.1 kg model at 100 Hz. They are not universal quadrotor gains. If the model mass or inertia changes a lot, they should be retuned and the hover test re-run. The controller does not reset the position to the target when it is unstable.
