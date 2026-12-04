"""按区域统计 SUMO 紧急事件，对比多个运行目录。"""
import collections
import json
import re
import sys
from pathlib import Path

RUNS = {
    "baseline": r"E:\v2x_control\results\Baseline_NoControl_seed42_p0.4_20261116_191923_ccfbb6",
    "nocav": r"E:\v2x_control\results\Group1_Centralized_seed42_p0.4_20261116_202133_522d84",
    "full_v2": r"E:\v2x_control\results\Group1_Centralized_seed42_p0.4_20261116_202133_8d144c",
    "novsl": r"E:\v2x_control\results\Group1_Centralized_seed42_p0.4_20261116_202133_377749",
}


def group(lane):
    if lane.startswith("ramp"):
        return "ramp"
    if "merge" in lane and lane.endswith("_0"):
        return "aux-end"
    return "mainline"


for name, d in RUNS.items():
    p = Path(d)
    if not p.is_dir():
        print(f"{name}: 目录不存在 {d}")
        continue
    s = json.loads((p / "summary.json").read_text(encoding="utf-8"))
    print(f"\n== {name} ==")
    print("  TTS=%.2f net=%.0f entry=%.0f thr=%.0f std=%.2f hb=%d sim=%.0f "
          "lat(mean/p95/max)=%.3f/%.3f/%.3f" % (
              s["tts_veh_h"], s["network_tts_veh_s"], s["entry_wait_tts_veh_s"],
              s["throughput_veh_h"], s["speed_std_mean_mps"], s["hard_braking_events"],
              s["simulated_seconds"], s["latency_mean_ms"], s["latency_p95_ms"],
              s["latency_max_ms"]))
    log = (p / "sumo_warnings.log").read_text(encoding="utf-8", errors="replace")
    br = re.findall(r"emergency braking on lane '([^']+)'", log)
    st = re.findall(r"emergency stop at the end of lane '([^']+)'", log)
    print("  SUMO紧急brake:", dict(collections.Counter(group(x) for x in br)),
          " stop:", dict(collections.Counter(group(x) for x in st)))
