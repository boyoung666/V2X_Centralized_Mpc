# Project Overview

## Purpose

V2X_Centralized_Mpc investigates centralized coordination of variable speed limits and ramp metering in a mixed HDV/CAV freeway corridor. The objective is to compare network-level traffic outcomes under reproducible demand, rather than optimize an isolated detector or report a weighted leaderboard score.

## Closed-loop design

SUMO simulates individual vehicle behavior. TraCI exposes observations and executes commands. The centralized controller aggregates those observations into five mainline cell densities and two ramp queues, estimates boundary demand, updates selected model parameters, and evaluates feasible control candidates.

Every second, the controller predicts 300 s ahead using 5 s model steps. A candidate holds its speed-limit and green-duration settings constant during prediction. The immediate action is executed and the model is reinitialized from measurements at the next control instant. This is a restricted finite-set receding-horizon implementation, not optimization over an unrestricted sequence of future actions.

## Cell geometry and conservation

| Cell | Mean longitudinal length (m) | Lanes | Total lane length (lane-km) |
| --- | ---: | ---: | ---: |
| main_sec1 | 766.50 | 3 | 2.29950 |
| main_merge1 | 176.03 | 4 | 0.70412 |
| main_sec2 | 412.50 | 3 | 1.23750 |
| main_merge2 | 176.03 | 4 | 0.70412 |
| main_sec3 | 446.00 | 3 | 1.33800 |

Density is measured in veh/km/lane. Multiplying density by total lane length recovers the vehicle count. The total lane length must not be multiplied by lane count again. This conversion was corrected on 2026-11-29, so historical tuning results are not automatically applicable to the corrected model.

A cell update adds inflow and subtracts outflow, with hourly rates multiplied by 5/3600. Demand and supply limit transfer between cells. Nominal per-lane capacities are 2000 veh/h for ordinary cells and 1400 veh/h for merge cells; jam density is 120 veh/km/lane. These are predictive-model parameters, not direct measurements of simulator capacity.

## Actions and objective

Two speed limits each have three levels and two ramp signals each have five green-duration levels. The unconstrained maximum is 225 combinations. Occupancy gates and dwell periods reduce the feasible set at each solve.

The objective accumulates predicted mainline and ramp vehicle time, adds normalized control-movement costs, and favors unchanged controls with a switching margin. The objective is an approximation to total vehicle time. In particular, the predictive state does not explicitly accumulate every rejected mainline boundary arrival counted by the external evaluation metric.

## Estimation and adaptation

Mainline demand is estimated from density, mean speed, and lane count, with smoothing and restrictions during active speed limiting. Ramp demand is estimated from a roughly 30 s queue-history window and an approximate outflow term. Ramp queue state uses vehicles present on the approach edge, including moving vehicles.

The capacity estimator smooths relatively uncongested flow proxies and takes the peak over a 600 s window. The overload trigger is the greater of 5100 veh/h and 93% of the estimated capacity. A separate capacity-drop coefficient starts at 0.5 and is updated with gain 0.03, bounded to [0.25, 0.85]. These quantities are model estimates, not proven physical capacity measurements.

Direct CAV speed/lane guidance, occupancy-band cost penalties, starvation penalties, and additional VSL occupancy gating are disabled by default. A declared ramp-storage constant is not implemented as a hard predictive queue bound.

## Evidence and current status

The completed post-fix normal-condition pair has identical traffic outcomes under baseline and centralized control: TTS 80.35025 veh-h, throughput 4732 veh/h, and 2450 completed vehicles. The controller solves without errors but retains default controls throughout this run.

This establishes execution and measurement consistency, not a performance gain. Potential explanations include switching penalties, demand/model mismatch, and action constraints. Their individual causal contributions have not been isolated. The next experimental step is to log candidate-level objective components and feasible sets before retuning parameters.

The incident batch is interrupted and the complete post-fix 18-condition matrix remains unfinished. Experiment execution remains paused until explicitly resumed.

## Further reading

- [Control API](CONTROL_API.md)
- [Evaluation Protocol](../EVALUATION.md)
- [Validation Record](../VALIDATION.md)
