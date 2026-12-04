"""调参诊断：对比基线与 group1 单轮的时序行为与急刹来源。"""
import csv
import json
import re
import statistics
import sys
from collections import Counter
from pathlib import Path

BASE = Path(r"E:\v2x_control\results\Baseline_NoControl_seed42_p0.4_20261116_191923_ccfbb6")
G1 = Path(r"E:\v2x_control\results\Group1_Centralized_seed42_p0.4_20261116_205735_a9f8d4")


def load_metrics(directory):
    return list(csv.DictReader((directory / "metrics.csv").open(encoding="utf-8-sig")))


def summarize(label, directory):
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    rows = load_metrics(directory)
    print(f"\n===== {label} =====")
    for key in ("tts_veh_h", "network_tts_veh_s", "entry_wait_tts_veh_s",
                "total_delay_veh_s", "throughput_veh_h", "speed_std_mean_mps",
                "hard_braking_events", "simulated_seconds",
                "latency_mean_ms", "latency_p95_ms", "latency_max_ms"):
        print(f"  {key:<26} {summary[key]:>12.3f}")
    # 每 300s 的状态
    print("  时段 | active入口等待 | ramp1q ramp2q | merge1 merge2速度 | 新急刹")
    for a in range(0, 2100, 300):
        sel = [r for r in rows if a <= float(r["time_sec"]) < a + 300]
        if not sel:
            continue
        mean = lambda f: statistics.mean(float(r[f]) for r in sel)
        mx = lambda f: max(float(r[f]) for r in sel)
        print(f"  {a:>4}-{a+300:<4} active={mean('active_vehs'):5.1f} entry={mean('entry_waiting_vehs'):5.1f}"
              f"({mx('entry_waiting_vehs'):3.0f}) q1={mx('ramp1_app_vehicle_count'):3.0f}"
              f" q2={mx('ramp2_app_vehicle_count'):3.0f}"
              f" v_m1={mean('main_merge1_speed'):5.1f} v_m2={mean('main_merge2_speed'):5.1f}"
              f" hb={sum(float(r['new_hard_braking_events']) for r in sel):5.0f}")
    # VSL 档位时间线（每 100s 的众数）
    v1 = Counter(), Counter()
    timeline = []
    for a in range(0, 2100, 100):
        sel = [r for r in rows if a <= float(r["time_sec"]) < a + 100]
        if not sel:
            continue
        mode1 = statistics.mode(r["vsl_1_mps"] for r in sel)
        mode2 = statistics.mode(r["vsl_2_mps"] for r in sel)
        g1 = statistics.mode(r["ramp1_meter"] for r in sel)
        g2 = statistics.mode(r["ramp2_meter"] for r in sel)
        timeline.append(f"{a}:{mode1}/{mode2} {g1}{g2}")
    print("  VSL1/VSL2 + 灯色(每100s众数):")
    for i in range(0, len(timeline), 6):
        print("   ", " | ".join(timeline[i:i + 6]))
    return summary


def warning_stats(directory):
    log = directory / "sumo_warnings.log"
    if not log.is_file():
        return
    text = log.read_text(encoding="utf-8", errors="replace")
    brakes = re.findall(r"performs emergency braking on lane '([^']+)'", text)
    stops = re.findall(r"performs emergency stop at the end of lane '([^']+)'", text)
    group = lambda lane: ("ramp" if lane.startswith("ramp") else
                          "aux(合流末端)" if re.search(r"_0(:|$)", lane) and "merge" in lane else
                          "mainline")
    print(f"  emergency braking 按区域: {dict(Counter(group(l) for l in brakes))}")
    print(f"  emergency stop 按区域:    {dict(Counter(group(l) for l in stops))}")
    print(f"  合计 braking={len(brakes)} stop={len(stops)}")


if __name__ == "__main__":
    for label, directory in (("基线", BASE), ("第1组", G1)):
        summarize(label, directory)
        print("  -- SUMO 紧急事件 --")
        warning_stats(directory)
