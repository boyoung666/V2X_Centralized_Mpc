# Control API

## Global centralized interface

The framework initializes each controller with `simulation_step_length` and `network_info`. The centralized implementation uses `step_control(current_step, observations)` and solves every ten simulation steps.

| Observation | Meaning |
| --- | --- |
| `cav_states` | Observable CAV state and available leader information |
| `loop_data` | Rolling detector aggregates; occupancy is a percentage |
| `edge_data` | Mean speed, vehicle count, halting count, lane-normalized density |
| `ramp_data` | Approach-edge vehicle/halting counts and signal state |
| `vsl_states`, `meter_states` | Current actuator state |
| `v2v_neighbors` | Available CAV communication topology |
| `sim_time`, `step_length` | Time in seconds |

Speed is in m/s and distance is in meters. Empty or invalid detector speed samples are not valid evidence of traffic recovery. Mainline lane indexing changes at four-lane merge segments: lane 0 is the auxiliary lane there.

Return action dictionaries with the following structure:

```python
return {
    "vsl_commands": {"vsl_1": 25.0},
    "meter_commands": {"ramp1_meter": "G"},
    "cav_commands": {},
}
```

Missing commands preserve previous targets. CAV `target_speed=-1` releases direct speed control. Lane changes on internal edges are skipped; invalid ordinary-edge lane indices are rejected. SUMO safety checks remain enabled.

## Local-node extension interface

The distributed extension uses `vehicle_step(local_observation, inbox, local_memory)` and `ramp_step(local_observation, local_memory)`. It does not receive the centralized global state. It is currently a template, not an implemented distributed-control baseline.

Vehicle sensing extends to 100 m and CAV communication to 150 m. Messages are delivered one 0.1 s step later, once, subject to range and vehicle availability at both send and receive times. Nodes have independent memory. Each vehicle controls only itself and each ramp callback controls its own signal; VSL remains at its default in this extension.

Each vehicle may send up to 16 messages per step, with a JSON payload limit of 4096 UTF-8 bytes per message. This idealized communication model does not simulate channel contention or random packet loss. The interfaces isolate information flow but do not sandbox arbitrary Python code.

## Diagnostics

`summary.json` includes `controller_sha256`, `scenario_sha256`, and demand fingerprints. The centralized controller additionally exports `controller_diagnostics`: corrected geometry, parameter overrides, solve attempts/failures, and actual solve latency statistics.

Top-level `latency_*` fields measure per-step callback time, including idle returns. `controller_diagnostics.solve_latency_*` measures actual solve attempts, including failures. These are distinct distributions and must not be reported interchangeably.
