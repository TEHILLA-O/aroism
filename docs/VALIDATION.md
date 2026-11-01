# Validation

Acceptance checks that are implemented as tests:

| Case | Expectation |
| --- | --- |
| Free fall, no thrust, no drag | Over 0.5 s, altitude within 5 cm of `z0 - ½gt²` after the first 50 ms |
| Hover allocation | Total thrust equals weight, torque cancels |
| Hover flight | Position RMSE under 0.20 m, peak error under 0.45 m, tilt under 0.35 rad over 6 s |
| Climb | Final altitude above 1.9 m from a 1.0 m start toward 2.2 m |
| Yaw torque | Positive yaw command produces positive body yaw rate |
| Drag direction | An eastward wind on a slow vehicle produces an eastward drag force |
| Sensor noise | Sample mean and standard deviation within a statistical tolerance; same seed repeats |
| Planning | A wall on the straight line is rejected; A* goes around; a full-span barrier fails |
| GPS outage | Horizontal covariance increases while updates are withheld |

Thresholds are for this model and these gains. They are not airworthiness limits.

A 6 s hover with seed 7, still air, and the default cascade gains held the spawn point. Measured position RMSE was 0 m, peak position error was 0 m, peak tilt was 0 rad, and the final position was `[0, 0, 1.2]` m. That is this model's equilibrium, not a measured aircraft. If a dependency upgrade moves PyBullet's integrator, re-run `tests/test_physics.py` before trusting a report. There is no flight-test campaign behind these figures.
