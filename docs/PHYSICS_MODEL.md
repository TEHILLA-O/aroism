# Physics model

PyBullet integrates the rigid body. AeroSim computes the forces and torques that are applied every physics step. The default step is 1/240 s. Linear and angular damping inside PyBullet are set to zero so the controller cannot hide behind solver damping. A small body-frame rotational drag term is applied explicitly and documented below.

## Translation

```
m a = T_body→world + D + m g + contact
```

`T` is the sum of rotor thrusts along body +Z. `g = [0, 0, -g]`. Contact forces come from PyBullet when the collision box touches the ground or an obstacle.

## Rotation

PyBullet integrates

```
I ω̇ = τ - ω × (I ω)
```

using the diagonal inertia stored on the body. AeroSim still builds `τ` itself from rotor geometry. The attitude controller adds the `ω × Iω` term so the requested torque is closer to the torque the mixer must produce.

## Rotors

X configuration. Motor positions are `(±d, ±d, 0)` with `d = arm / √2`.

```
thrust_i = health_i · (ρ / ρ_ref) · k_F · ω_i²
reaction_i = health_i · (ρ / ρ_ref) · k_M · ω_i² · yaw_sign_i
τ = Σ (r_i × [0, 0, thrust_i]) + [0, 0, Σ reaction_i]
```

Thrust cannot be negative: rotor speed is clipped to `[ω_min, ω_max]` before squaring. Health is unknown to the mixer, so a motor at 60% health reduces authority instead of being quietly compensated in the allocation.

Default vehicle, engineering estimates rather than a measured CAD model:

- mass 1.1 kg
- inertia diag(0.011, 0.011, 0.020) kg·m²
- arm 0.17 m
- k_F chosen so hover is near 700 rad/s in the reference atmosphere
- k_M / k_F = 0.02 m

Hover trim:

```
ω_hover = sqrt(m g / (4 k_F ρ/ρ_ref))
```

The test `test_hover_allocation_balances_weight_and_cancels_torque` checks that four equal hover speeds produce weight and zero torque.

## Motors

Each motor is a first-order lag

```
ω ← ω + (dt / τ) (ω_cmd - ω)
```

with `τ = 0.025` s, then saturated. Commands below zero are clipped to zero.

## Drag

Relative air velocity is `v - v_wind`. In the body frame

```
D_body = -0.5 ρ |v_rel| (C_d ⊙ A ⊙ v_rel)
```

and the force is rotated back to the world. This is a diagonal quadratic drag model. It does not include induced inflow, rotor-to-rotor interference, or ground effect.

Rotational drag is linear: `τ_rot = -c ⊙ ω_body` with small coefficients `(0.002, 0.002, 0.001)`. It is not a validated rotor-damping experiment. The hover and free-fall tests still have to pass with translational drag disabled or negligible, so this term is not being used to fake stability.

## Wind

The air velocity is a steady ENU vector, optional linear shear with altitude, and two independent Ornstein–Uhlenbeck gusts (a slower gust and a faster turbulence term). Each simulation has its own seeded generator. The UI's "direction" is the meteorological from-direction: a wind from the east has air moving west, which is `-X` in ENU.

## Worlds

Open field, wind field, urban blocks, warehouse, precision pads, and a synthetic mountain heightfield. Geometry is generated in code. Nothing is a scanned or copyrighted city model.

## What is not modelled

CFD, blade element theory, motor electrical dynamics beyond the speed lag, structural failure, and ground effect. Collision severity stored in the log is `normal force × speed`, a proxy, not a damage model.
