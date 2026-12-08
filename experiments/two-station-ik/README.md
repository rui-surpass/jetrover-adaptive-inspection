# Two-Station IK Benchmark

Six cases combine high and low stations with nominal start, 15 mm retreat, and 30 mm retreat plus a 0.035 rad joint-1 offset. Each case evaluates DLS, SVD PINV and bounded TRF with 16 search starts and common imaging acceptance rules.

- [Controlled results](controlled-results.json) — each solver found an accepted numerical endpoint in all six cases.
- [Earlier results](earlier-results.json) — each solver succeeded in four of six cases. The low-station retreat and offset cases did not reach an accepted endpoint.
- [Archived-task timings](archived-task-timing.json) — separate numerical comparisons with three timing repeats per task.
- [Combined results CSV](results.csv) — 36 case–solver records across the two suites.

See the [simulation guide](../../docs/simulation.md) for local execution and prerequisites. The results cover endpoint search and synthetic recapture. MoveIt trajectories and physical robot runs are separate experiments.
