# Failure modes, fixes, and results

Honest engineering notes for this project. Nothing here is invented for polish.

## What can go wrong

- **Expecting a validated airframe model.** Drag is a simple quadratic term with no rotor interference or ground effect, GNSS is a noisy local measurement rather than satellites, and battery power is an estimate. Impact: results that do not transfer to a real quadrotor.
- **Results that differ across machines.** The same seed repeats on the same machine and build, but bit identical results across operating systems are not promised.
- **Reading safety checks as certification.** They are simulated mission limits only.
- **Installing PyBullet without a compiler.** It needs g++, so on a machine without one the simulator has to run in Docker.

## What went wrong

1. **The headless hover run crashed while writing its PDF report.** fpdf2 ran out of horizontal room because the x position was not reset after each `multi_cell`. The CI hover step was red for the same reason. Fixed on 1 November 2026 (`7e304dd`); the run now writes result.json, telemetry, a PNG and the PDF.

## Results

- 1 November 2026, in Docker with Python 3.12: ruff clean and 49 pytest passed, and the headless hover scenario completed after the fix.
- The frontend, the Gym environment and the other scenarios were not checked by hand.
