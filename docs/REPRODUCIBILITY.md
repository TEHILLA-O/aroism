# Reproducibility

Each scenario stores the seed, physics rate, controller version, simulator version, environment, and initial state. `ScenarioConfig.fingerprint` is a hash of the canonical JSON.

Randomness uses `numpy.random.Generator` instances spawned from `SeedSequence(seed)`. Sensors, gusts, and the estimator do not touch the global NumPy random state.

Two runs with the same scenario and seed on the same machine and dependency set are expected to match position traces within `1e-6` m in the determinism test. That is a same-environment check. Different BLAS builds, PyBullet builds, or processors can diverge. Do not treat a cross-machine difference smaller than the hover tolerance as a logic bug without repeating the run locally.

Telemetry is written as Parquet and CSV with a simulation-time column. The catalogue row in SQLite points at that file and stores the fingerprint. Replay reads those samples. It does not re-roll the gust process and call the result a replay.
