# Experiments

Record the code revision, scenario configuration, random seed, map resolution, sensor configuration, and software versions for every run.

## Initial metrics

| Metric | Definition |
|---|---|
| Goal success rate | Successful goal arrivals / total runs |
| Collision rate | Runs with one or more collisions / total runs |
| Path efficiency | Shortest collision-free path length / executed path length |
| Time to goal | Simulated seconds from start to goal |
| Mapping error | Occupancy classification agreement against ground truth |
| Localization error | Position and heading error against simulator ground truth |
| Compute time | Wall-clock time per planning or perception update |

## Experiment rules

- Run stochastic scenarios with multiple recorded seeds.
- Report mean, standard deviation, and sample count.
- Separate tuning scenarios from held-out evaluation scenarios.
- Include failure cases, not only successful demonstrations.
- Do not claim real-world performance from simulation-only results.
