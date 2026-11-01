# Performance

`benchmarks/bench_step.py` times 2400 physics steps of one quadrotor in the open field, including the controller, sensors, and telemetry. One measurement on this development machine:

- CPU: Intel Core i7-9750H
- OS: Windows, Python 3.12, PyBullet 3.2.7 built from source for this interpreter
- 2400 steps in 14.783 s
- 162.4 steps/s
- real-time factor 0.68 at 240 Hz

That is one process on one machine. It is not a hard real-time guarantee, and a different CPU or a prebuilt PyBullet wheel can land elsewhere. The interactive server will run slower than the wall clock when a chunk of physics steps overruns its budget.

The interactive server batches steps into a chunk near the stream rate (default 30 Hz) and then sleeps for the remaining wall time. If the chunk overruns, physics still advances one fixed step at a time and the real-time factor drops. That is not a hard real-time scheduler. Windows sleep resolution is too coarse to pace every 1/240 s individually, which is why the sleep happens per chunk.

Rendering interpolates the latest two snapshots. Interpolation does not write back into the simulation.

## C++

No C++ extension is included. A single quadrotor at 240 Hz, with the sensor and controller stack, is not limited by a Python loop in a way that would justify a second implementation. If `bench_step.py` on a target machine shows the real-time factor stuck below 1 because of a specific kernel, that kernel is the candidate for a measured port. A wrapper without that measurement would only add a build.
