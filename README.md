# V2X_Centralized_Mpc

Centralized model predictive control for mixed-traffic freeway corridors, implemented in Python with SUMO and TraCI.

The controller coordinates variable speed limits and ramp metering across two consecutive merge bottlenecks. A cell transmission model predicts traffic evolution, and a finite set of control combinations is evaluated every second. The repository includes the simulation framework, reproducible demand generation, controller implementation, evaluation tools, and recorded experiment evidence.

> **Status:** experimental prototype. The completed post-fix comparison currently shows **0% improvement** over the uncontrolled baseline for seed 42, 40% CAV penetration, and the normal scenario. The full post-fix benchmark matrix has not been completed. Earlier results belong to earlier controller revisions.

## Architecture

```mermaid
flowchart LR
    S[SUMO mixed-traffic simulation] -->|TraCI observations| O[State and demand estimation]
    O --> M[CTM prediction and online parameter updates]
    M --> F[Finite-set receding-horizon optimization]
    F -->|Speed limits and ramp signals| S
    S --> E[Metrics and reproducibility checks]
```

The prediction model contains five mainline cells and two ramp queues. Each candidate assumes constant speed limits and green durations over the prediction horizon. Only the immediate control action is applied before the controller observes the network again.

## Features

- Joint optimization of two variable speed limits and two ramp-metering signals.
- Five-cell CTM with demand/supply propagation and merge-capacity approximations.
- Online capacity estimation and capacity-drop coefficient updates.
- Occupancy-based action gating, minimum dwell periods, and switching penalties.
- Fixed per-vehicle demand manifests for reproducible controller comparisons.
- Normal and stopped-vehicle incident scenarios.
- Independent reporting of travel time, delay, throughput, smoothness, braking, and latency.
- Source fingerprints, scenario hashes, raw metrics, and paired comparison reports.

The active controller does not issue individual CAV speed or lane-change commands. CAV penetration still affects the underlying traffic simulation.

## Scenario

A roughly 2 km, one-way corridor has three mainline lanes and two entrance ramps near 800 m and 1400 m. Each merge temporarily introduces an auxiliary lane. Mainline demand is 3600 vehicles/hour.

| Time (s) | Ramp 1 demand (veh/h) | Ramp 2 demand (veh/h) |
| --- | ---: | ---: |
| 0-300 | 225 | 100 |
| 300-600 | 1800 | 100 |
| 600-900 | 225 | 1450 |
| 900-1200 | 1800 | 1450 |
| 1200-1800 | 225 | 100 |

The full demand manifest contains 2450 vehicles. Demand generation lasts 1800 s, followed by up to 900 s of clearance. The simulation step is 0.1 s.

## Getting started

Use Python 3.12 or newer and SUMO 1.27.1. Recorded checks include Python 3.12 and 3.14 on Windows; earlier experiments also ran on Linux. Install the SUMO application separately. The framework can load TraCI from the selected SUMO installation.

```powershell
git clone https://github.com/boyoung666/V2X_Centralized_Mpc.git
cd V2X_Centralized_Mpc
python run_simulation.py --check
```

If SUMO is installed in a custom location, point `SUMO_HOME` to its installation root:

```powershell
$env:SUMO_HOME = "C:\Program Files\Eclipse\Sumo"
python run_simulation.py --check
```

If the Python interfaces are missing, install `requirements.txt`. Optional SSH and report-generation dependencies are listed separately in `requirements-tools.txt`.

```powershell
python -m pip install -r requirements.txt
# Optional:
python -m pip install -r requirements-tools.txt
```

## Running simulations

The centralized controller retains the CLI identifier `group1` for compatibility with stored runs and existing scripts. `baseline` runs without intervention. The `group2` and `group3` entries are unimplemented extension interfaces, not completed comparison methods.

```powershell
python run_simulation.py --controller baseline
python run_simulation.py --controller group1
python run_simulation.py --controller group1 --gui
python run_simulation.py --controller group1 --accident
```

A short run checks execution only; the first 90 s does not cover peak demand:

```powershell
python run_simulation.py --controller group1 --duration 90 --drain-duration 180
```

These are manual entry points. Experiment execution is currently paused; documentation and repository maintenance do not restart it.

## Default control parameters

| Parameter | Value |
| --- | --- |
| Control interval | 1 s |
| Prediction step / horizon | 5 s / 60 steps = 300 s |
| Speed-limit levels | 27.78, 25.00, 22.22 m/s (approximately 100, 90, 80 km/h) |
| Signal cycle | 20 s |
| Green-duration levels | 20, 15, 10, 5, 2 s |
| Maximum candidate combinations | 225, reduced by gating and dwell constraints |
| Speed-limit / metering dwell | 30 control intervals each |
| Ramp occupancy gate | 16% |
| Movement penalty / switching margin | 0.4 / 0.7 |
| Capacity-estimation window / EMA weight | 600 s / 0.1 |
| Overload trigger | max(5100 veh/h, 0.93 x estimated capacity) |
| Initial capacity-drop factor / update gain | 0.50 / 0.03 |
| Capacity-drop factor bounds | 0.25-0.85 |

Parameters can be overridden through the `G1_MPC_*` environment variables documented in the controller source. Overrides are recorded in run diagnostics. Current defaults were inherited from earlier experiments and are not established optima for the corrected geometry.

See [Project Overview](docs/PROJECT_OVERVIEW.md) for modeling assumptions and [Control API](docs/CONTROL_API.md) for observation and action contracts.

## Recorded post-fix comparison

The following paired runs use seed 42, 40% CAV penetration, and the normal scenario:

| Metric | Baseline | Centralized MPC |
| --- | ---: | ---: |
| Completed vehicles | 2450 / 2450 | 2450 / 2450 |
| Clearance time (s) | 1878.3 | 1878.3 |
| Total time spent (veh-h) | 80.35025 | 80.35025 |
| Total delay (veh-s) | 124653.33 | 124653.33 |
| Throughput (veh/h) | 4732 | 4732 |
| Mean spatial speed standard deviation (m/s) | 8.083724 | 8.083724 |
| Hard-braking events | 4693 | 4693 |
| Collisions / teleports | 0 / 0 | 0 / 0 |

The controller completed 1878 solves without exceptions while retaining default speed limits and fully green ramp signals. Actual solve latency averaged 6.406 ms, with P95 of 24.024 ms and a maximum of 75.504 ms on the recorded machine. Per-step callback timing includes idle returns and is reported separately.

![Recorded normal-scenario traffic](docs/images/recorded_traffic.png)

The two controllers have identical traffic traces in this pair, so a single trace is shown for each quantity. Empty-edge speed samples are omitted. Shading identifies the simultaneous ramp-demand peak.

Evidence: `results/geometry_fix_20261129/normal/batch_20261129_220609_776243/`. The interrupted incident batch is explicitly marked incomplete. Earlier batches under `results/formal_server/` remain historical evidence and do not establish performance of the corrected controller.

## Evaluation and tests

The full benchmark uses seeds 42, 43, 44; CAV penetrations 20%, 40%, 60%; and normal/incident scenarios. Each implemented controller has 18 conditions. The formal command adds the matching baseline automatically:

```powershell
python run_experiments.py --formal --controllers group1
python compare_results.py "results/formal/<batch-directory>"
```

Read [Evaluation Protocol](EVALUATION.md) before drawing performance conclusions and [Validation Record](VALIDATION.md) for the scope of completed checks.

```powershell
python -m unittest discover -s tests -v
# Optional integration checks; these start SUMO:
$env:V2X_INTEGRATION = "1"
python -m unittest discover -s tests -v
```

## Repository layout

```text
controllers/       Controller implementations and extension interfaces
network/           SUMO network, routes, detectors, and configuration
run_simulation.py  Single-run orchestration
run_experiments.py Batch orchestration
metrics.py         Metric definitions
evaluation.py      Pairing and aggregate comparison rules
tests/             Unit and SUMO integration tests
docs/              English technical documentation
report/            Analysis scripts, figures, and personal learning notes
output/pdf/        Generated learning report
results/           Raw experiments and comparison artifacts
validation/        Historical framework regression evidence
tools/             Network preparation utilities
```

Personal learning reports remain in their original language; the project-facing README, overview, API, evaluation, and validation documentation are English.

## Configuration and version management

Server access uses ignored `server.local.json` or `V2X_SERVER_HOST`, `V2X_SERVER_PORT`, `V2X_SERVER_USER`, and `V2X_SERVER_PASSWORD`. Use `server.example.json` as a template. Never commit credentials or private keys.

Completed work is committed and pushed to this repository. Historical revisions are retained through Git and the `archive/pre-geometry-fix-20261129` and `archive/pre-learning-report-20261129` tags, rather than separate backup folders. Raw experiment evidence is preserved without line-ending conversion so recorded file hashes remain meaningful.

## Limitations

This is a simulation research prototype. The corrected controller has not demonstrated traffic improvement in the completed post-fix condition. Demand estimation, merge dynamics, switching costs, and action constraints need further diagnosis. The CTM objective approximates vehicle time and does not fully reproduce every boundary queue included in the external TTS metric. Neither this finite candidate search nor the simulator establishes global optimality or real-world deployment readiness.
