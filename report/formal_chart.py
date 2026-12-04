"""正式批测结果汇总：读取 metric_comparison/ 输出，生成配对改善率图并打印聚合表。

用法：python report/formal_chart.py <batch目录>
"""
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
plt.rcParams["axes.unicode_minus"] = False

METRIC_LABELS = {
    "tts_veh_h_improvement_pct": "TTS 改善%",
    "total_delay_veh_s_improvement_pct": "总延误改善%",
    "throughput_veh_h_improvement_pct": "吞吐改善%",
    "speed_std_mean_mps_improvement_pct": "速度标准差改善%",
    "hard_braking_per_1000_departed_improvement_pct": "急刹率改善%",
}


def main(batch):
    batch = Path(batch)
    mc = batch / "metric_comparison"
    status = json.loads((mc / "report_status.json").read_text(encoding="utf-8"))
    print("== report_status ==")
    print(json.dumps(status, ensure_ascii=False, indent=2))

    paired = list(csv.DictReader((mc / "paired_metrics.csv").open(encoding="utf-8-sig")))
    aggregate = list(csv.DictReader((mc / "aggregate_metrics.csv").open(encoding="utf-8-sig")))

    print("\n== 逐条件配对（status=valid 才有改善率）==")
    header = f"{'seed':>4} {'CAV':>4} {'scenario':>9} {'status':<28} " + \
             " ".join(f"{v:>16}" for v in METRIC_LABELS)
    print(header)
    for row in paired:
        cells = " ".join(f"{(row.get(k) or '-'):>16}" for k in METRIC_LABELS)
        print(f"{row['seed']:>4} {row['cav_penetration']:>4} {row['scenario']:>9} "
              f"{row['status']:<28} {cells}")

    print("\n== 聚合（三种子均值 / 样本标准差）==")
    for row in aggregate:
        line = [f"CAV={row['cav_penetration']} {row['scenario']} "
                f"complete={row['complete']} valid={row['valid_seed_count']}/3"]
        for key in METRIC_LABELS:
            mean, std = row.get(key + "_mean"), row.get(key + "_std")
            line.append(f"{METRIC_LABELS[key]}=" +
                        (f"{float(mean):+.2f}±{float(std):.2f}pp" if mean not in (None, "") else "n/a"))
        print("  " + " | ".join(line))

    # ---- 图：各条件 TTS 改善率 ----
    valid = [r for r in paired if r["status"] == "valid" and r["tts_veh_h_improvement_pct"]]
    if valid:
        fig, ax = plt.subplots(figsize=(11, 5))
        labels = [f"{r['seed']}/p{float(r['cav_penetration']):.0%}/{r['scenario'][:3]}"
                  for r in valid]
        values = [float(r["tts_veh_h_improvement_pct"]) for r in valid]
        colors = ["#3fb950" if v >= 0 else "#f85149" for v in values]
        ax.bar(range(len(values)), values, color=colors)
        ax.axhline(0, color="#8b949e", linewidth=1)
        ax.set_xticks(range(len(values)))
        ax.set_xticklabels(labels, rotation=45, ha="right")
        ax.set_ylabel("TTS 改善率 (%)  正值=优于基线")
        ax.set_title("第 1 组 vs 基线：逐条件 TTS 配对改善率（正式 18 条件）")
        ax.grid(alpha=.3, axis="y")
        for i, v in enumerate(values):
            ax.text(i, v + (0.3 if v >= 0 else -0.8), f"{v:.1f}", ha="center", fontsize=8)
        fig.tight_layout()
        out = Path(__file__).parent / "figures" / "fig6_formal_tts_improvement.png"
        fig.savefig(out, dpi=140)
        print(f"\nsaved {out}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("用法: formal_chart.py <batch目录>")
    main(sys.argv[1])
