# Evaluation Protocol

Evaluate traffic efficiency, throughput, smoothness, and computational latency separately. There is no weighted score or combined ranking.

## Fixed benchmark matrix

| Setting | Value |
| --- | --- |
| Random seeds | 42, 43, 44 |
| CAV penetration | 20%, 40%, 60% |
| Scenarios | Normal traffic and a stopped-vehicle incident |
| Demand | Mainline 3600 veh/h plus pulsed ramp demand; 2450 scheduled vehicles |
| Duration | 1800 s demand plus up to 900 s clearance |
| Simulation step | 0.1 s |
| Incident | Request a suitable vehicle on main_merge1_1 at or after 600 s; stop it for 300 s |
| Execution | Same machine, Python/SUMO versions, framework, and scenario; sequential headless runs |

Each controller has 18 conditions. Comparing baseline with the centralized controller requires 36 runs. Match each algorithm run to the baseline with the same condition before aggregating seeds. Do not select the best seed or combine unrelated batches.

Freeze source and scenario files during a benchmark. Report any internal random seed. Avoid concurrent benchmarking because latency depends on host load.

## Commands

The following commands are manual entry points; current experiment execution is paused.

```powershell
python run_experiments.py --formal --controllers baseline
python run_experiments.py --formal --controllers group1
```

Formal mode automatically includes baseline and enforces the fixed matrix. Without `--formal`, batch settings are configurable for debugging. Unimplemented extension templates are not valid performance methods.

Each invocation creates a separate batch directory under `results/formal/`:

| Artifact | Contents |
| --- | --- |
| batch_plan.json | Expected conditions and run count |
| comparison.csv | Per-run metrics, identifiers, scenario and demand fingerprints |
| Individual run directories | Summary, time series, trip records, detectors, demand, warnings |
| failed_runs.json | Failed conditions; remaining runs continue |
| metric_comparison/paired_metrics.csv | Same-condition baseline/algorithm values and improvements |
| metric_comparison/aggregate_metrics.csv | Per-penetration/scenario means and sample standard deviations |
| metric_comparison/report_status.json | Valid pairs, missing conditions, and invalidity reasons |

Refresh a completed batch report with:

```powershell
python compare_results.py "results/formal/<batch-directory>"
```

## Metric definitions

| Metric | Definition | Direction |
| --- | --- | --- |
| TTS (veh-h) | Vehicle time in the network plus waiting after planned departure but before insertion, integrated at 0.1 s | Lower |
| Total delay (veh-s) | SUMO timeLoss plus entry waiting | Lower |
| Throughput (veh/h) | Arrivals in the 0-1800 s demand window divided by that window duration, scaled to one hour | Higher |
| Speed standard deviation (m/s) | Time average of the per-step spatial speed standard deviation of active vehicles | Lower |
| Hard-braking rate | Entries into acceleration below -3.5 m/s² per 1000 departed vehicles; a continuous episode counts once | Lower |
| Callback latency (ms) | Per-step controller callback wall time; mean, P95, and maximum | Report absolute values |

For lower-is-better metrics, improvement = (baseline - algorithm) / baseline x 100%. For throughput, improvement = (algorithm - baseline) / baseline x 100%. Positive values mean improvement; retain negative values. Leave percentage improvement undefined when baseline is zero, while retaining absolute metrics.

Calculate paired percentages per seed before taking their mean and sample standard deviation. The standard deviation of a percentage improvement is in percentage points. Do not compute latency improvement percentages against the nearly empty baseline callback.

Top-level callback timing includes idle controller returns. The centralized controller's `controller_diagnostics.solve_latency_*` fields separately describe actual solve attempts, including failures. Distinguish these distributions.

## Pair validity

An algorithm must be implemented, all scheduled vehicles must clear, collisions and teleports must be zero, and a requested incident must actually occur. Invalid or truncated runs do not produce improvement claims.

Seed, CAV penetration, scenario, duration, time step, requested incident settings, demand SHA256, shared framework/network fingerprint, and SUMO version must match. Source fingerprints distinguish algorithm revisions; they are not expected to match baseline source.

Duplicate runs for the same condition are ambiguous. Select a single intended batch rather than automatically choosing the best result. The incident vehicle may depend on the evolving traffic state, so retain both vehicle IDs. If actual incident start times differ by more than one step (0.1 s), mark `accident_time_mismatch` and report absolute metrics without a matched-condition improvement claim.

A missing or invalid seed makes the three-seed aggregate incomplete. Do not represent a partial aggregate as the complete benchmark.

## Current evidence boundary

The corrected centralized controller has one completed normal-condition pair: seed 42, 40% CAV. Its traffic metrics equal baseline. The post-fix incident batch is incomplete and the full post-fix matrix has not run to completion. Historical batches must remain identified by controller revision; they are not evidence of corrected-controller improvement.
