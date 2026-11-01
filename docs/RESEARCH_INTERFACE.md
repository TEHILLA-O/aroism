# Research interface

`AeroSimEnv` in `research/gym_env.py` follows the Gymnasium `reset` / `step` contract.

Tasks:

- `hover` — hold `[0, 0, 1.2]`
- `waypoint` — fly to `[3, 2, 1.5]`
- `wind` — hover in a gusty wind
- `avoid` — the urban world, same reward shape

Observations:

- `ground_truth` — position, velocity, Euler angles, body rate
- `noisy` — GPS, accelerometer, gyroscope, with zeros where a sample was not delivered
- `estimated` — filter position, velocity, Euler, rate

Actions:

- `velocity` — world velocity and yaw rate, tracked by the PID. Easiest.
- `attitude_rate` — body rate plus a collective thrust around hover. The position loop is out of the way.
- `motors` — four normalised rotor speeds. The mixer does not rewrite them.

Reward is negative position error, speed, and tilt. Termination is a crash, an excessive tilt, or a recorded collision. Truncation is the step limit.

Compare policies on the same scenario, the same seeds, and the same observation and action mode. The PID is the baseline already in the simulator. This package does not include a trained network and does not claim sim-to-real transfer.
