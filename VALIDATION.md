# Validation Record

This record separates historical simulation-framework checks from verification of the corrected centralized controller. It describes only the stated environments and scenarios; passing interface tests does not establish traffic-control effectiveness.

## Corrected controller verification

On 2026-11-29, Windows with Python 3.14.8 and SUMO 1.27.1 passed all 32 tests, including four real SUMO integration tests. Checks cover physical cell geometry, recovery of vehicle counts from lane-normalized density, one-step vehicle conservation, active-versus-idle solve timing, failure timing, and diagnostic export, in addition to the shared framework checks.

On 2026-12-04, repository preparation reran the suite without integration mode: 28 tests passed and four integration tests were skipped. No simulation benchmark was restarted.

The completed post-fix normal-condition pair uses seed 42 and 40% CAV:

| Metric | Baseline | Corrected centralized MPC |
| --- | ---: | ---: |
| Completed vehicles | 2450 / 2450 | 2450 / 2450 |
| Clearance time (s) | 1878.3 | 1878.3 |
| TTS (veh-h) | 80.35025 | 80.35025 |
| Throughput (veh/h) | 4732 | 4732 |
| Collisions / teleports | 0 / 0 | 0 / 0 |

The controller performed 1878 solves without exceptions, but both VSL states stayed at their default limit and both ramp signals remained green. Traffic improvement is zero in this condition. The evidence does not establish whether other conditions improve or deteriorate.

Actual solve timing: mean 6.4061 ms, P95 24.0243 ms, maximum 75.5042 ms. Per-step callback timing is a different distribution. The incident benchmark was interrupted at the owner's request before any full incident run completed.

Evidence: `results/geometry_fix_20261129/normal/batch_20261129_220609_776243/`. The interrupted batch contains `paused_by_user.json`. Source snapshots and SHA256 values remain under `results/geometry_fix_20261129/source_snapshot/`.

## Historical framework validation

The original framework validation was recorded on 2026-09-29 using Windows, Python 3.12.14, and SUMO/TraCI/sumolib 1.27.1. At that time all controller extension entries were unimplemented templates. Those empty-template runs test framework behavior, not implemented control effectiveness.

Recorded checks included:

- 28 regression checks, including three real SUMO tests for observations, actuators, exception cleanup, and incident recovery.
- Twelve short runs: four controller entries at CAV penetrations 0%, 40%, and 100%; identical demands and TTS under inactive templates.
- A GUI simulation with 17/17 vehicles completed and no collisions or teleports.
- Fixed-demand generation, exact route counts, vehicle-type endpoint checks, entry waiting, hard-braking episode counting, and invalid-action rejection.

| Historical scenario | Seed | CAV | Completed | Clearance time (s) | TTS (veh-h) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Uncontrolled normal baseline | 42 | 40% | 2450 / 2450 | 1878.3 | 80.3503 |
| Stopped-vehicle incident | 43 | 40% | 2450 / 2450 | 1880.7 | 79.9941 |

Both completed without collisions or teleports. The incident started at 600.0 s and lasted 300 s. Because the two rows use different seeds, their TTS difference is not a causal incident-effect estimate.

## Bottleneck observability

| Time interval (s) | Merge 1 mean speed (km/h) | Merge 2 mean speed (km/h) |
| --- | ---: | ---: |
| 100-300 | 88.61 | 88.63 |
| 300-600 | 40.40 | 84.99 |
| 600-900 | 47.86 | 35.82 |
| 900-1200 | 47.02 | 25.47 |
| 1500-1800 | 87.36 | 40.75 |

The recorded baseline reached 71 vehicles waiting for insertion and a maximum stopped queue of 42 vehicles on the second ramp approach. At 1800 s, 84 vehicles were still active and continued to clearance.

Evidence: `validation/baseline_metrics.csv`, `validation/baseline_summary.json`, `validation/accident_summary.json`, and `validation/batch_comparison.csv`.

## Local-node interface checks

The local extension receives no centralized dynamic state. Vehicles observe themselves, vehicles within 100 m, nearby CAV IDs within 150 m, and received messages. Ramp nodes observe only the corresponding approach, detector, and signal. Static maps are available, and node memories are isolated.

Checks cover sensing/communication boundaries, copies of input data, one-step message delivery, broadcast/unicast behavior, departure and out-of-range drops, per-node action permissions, JSON validity, payload/message limits, and independent memory. This interface is an information-isolation contract, not an arbitrary-code security sandbox.

A real local-interface run cleared 33/33 vehicles without collisions or teleports. A full inactive distributed-template run at seed 42 and 40% CAV matched the uncontrolled baseline, including TTS 80.35025 veh-h and throughput 4732 veh/h, and correctly remained invalid as an implemented algorithm.

Evidence: `validation/distributed_batch_comparison.csv` and `validation/distributed_summary.json`.

## Evaluation tooling checks

Comparison checks cover the fixed 18-condition matrix, matching fingerprints, signed improvements, zero baselines, incident-time mismatches, duplicates, invalid or nonfinite metrics, complete seed coverage, sample standard deviations, and continuing a batch after a failed condition.

A short evaluation batch completed four 17-vehicle runs and correctly excluded the three inactive templates from performance pairing. Historical baseline-only validation covered all 18 conditions: all 2450 vehicles completed in every run, with zero collisions/teleports and clearance times 1874.7-2013.1 s. All nine incidents began at 600.0 s. That baseline matrix used parallel execution for traffic-integrity validation; its latency is not a sequential benchmark result.

Evidence: `validation/evaluation_batch_smoke.csv`, `validation/formal_baseline_matrix.csv`, and `validation/formal_baseline_status.json`.

## Environment handling

Environment resolution checks cover explicit SUMO_HOME priority, invalid paths, common Windows installation directories, and loading SUMO's bundled TraCI tools without separate pip packages. A standalone non-Conda Python 3.12.14 setup passed 19 checks, including three real simulations that completed 33, 50, and 132 vehicles without collisions or teleports.

Historical GUI initialization encountered Windows code-integrity failures involving a SUMO graphics dependency. Subsequent checks succeeded after process-level DLL path handling. No system security policy was disabled. Environment-specific failures must be diagnosed using the actual installation and local system logs.
