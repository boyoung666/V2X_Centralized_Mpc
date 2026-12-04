"""标定合流元胞密度 -> 线圈占有率 的映射（用于 MPC 占有率带软约束）。

用正式批测基线运行的 metrics.csv（合流密度、速度）与 detectors.xml
（瓶颈线圈 10 s 占有率）按时间配对，拟合 occ% ≈ a + b·k。
"""
import csv
import glob
import json
import statistics as st
import xml.etree.ElementTree as ET
from pathlib import Path

BASE = Path(r"E:\v2x_control\results\formal_server")


def pairs(run_dir, cell, loop_id, lane_km=0.6):
    rows = list(csv.DictReader((Path(run_dir) / "metrics.csv").open(encoding="utf-8-sig")))
    dens = {}
    for r in rows:
        t = float(r["time_sec"])
        k = float(r[f"{cell}_vehicle_count"]) / lane_km
        dens[int(t // 10)] = (dens.get(int(t // 10), []) or [])
        dens[int(t // 10)].append(k)
    out = []
    root = ET.parse(str(Path(run_dir) / "detectors.xml")).getroot()
    for iv in root.findall("interval"):
        if iv.get("id") != loop_id:
            continue
        bucket = int(float(iv.get("begin")) // 10)
        if bucket not in dens or not dens[bucket]:
            continue
        out.append((st.mean(dens[bucket]), float(iv.get("occupancy", 0.0))))
    return out


def fit(samples):
    xs = [s[0] for s in samples]
    ys = [s[1] for s in samples]
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    num = sum((x - mx) * (y - my) for x, y in samples)
    den = sum((x - mx) ** 2 for x in xs)
    b = num / den if den else 0.0
    a = my - b * mx
    # R^2
    ss_res = sum((y - (a + b * x)) ** 2 for x, y in samples)
    ss_tot = sum((y - my) ** 2 for y in ys)
    return a, b, 1 - ss_res / ss_tot if ss_tot else 0.0, n


if __name__ == "__main__":
    runs = sorted(BASE.glob("batch_20261120_015958_8888a4/Baseline*"))
    plan = [("main_merge1", "loop_bottleneck1"), ("main_merge2", "loop_bottleneck2")]
    for cell, loop in plan:
        samples = []
        for d in runs:
            if not (Path(d) / "metrics.csv").is_file():
                continue
            samples.extend(pairs(d, cell, loop))
        if not samples:
            print("no samples for", cell)
            continue
        a, b, r2, n = fit(samples)
        xs = sorted(s[0] for s in samples)
        print(f"{cell}: n={n} occ% = {a:.2f} + {b:.3f}*k, R2={r2:.3f}, "
              f"k_p10={xs[len(xs)//10]:.1f} k_p50={xs[len(xs)//2]:.1f} k_p90={xs[9*len(xs)//10]:.1f}")
        for k in (14, 20, 21, 24, 30):
            print(f"   k={k} -> occ≈{a + b * k:.1f}%")
