# Experiment design

`engine/experiment/batch.py` repeats one scenario across seeds. The summary reports mean, median, standard deviation, the 5th and 95th percentiles, and a 95% interval.

Intervals for continuous metrics use a normal approximation. Intervals for completion and collision rates use a Wilson interval. Both are descriptive. A difference that fits inside either interval is not reported as a meaningful effect. The comparison helper returns deltas and says so in the payload.

Interactive batches from the UI default to a handful of seeds so a laptop can finish them. Increase the seed list for a real study. Workers above 1 use separate processes, each with its own PyBullet client. Do not share one physics client across those jobs.

Reports in `engine/report/report.py` list the scenario, seed, fingerprint, metrics, and the model limitations next to the plots. Simulated numbers are labelled as simulated.
