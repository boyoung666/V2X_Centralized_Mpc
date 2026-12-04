"""生成第 1 组报告用的时序对比图。

用法：
    python report/make_charts.py --baseline <基线轮目录> --group1 <算法轮目录> [--out report/figures]
输入为 run_simulation.py 产生的单轮结果目录（含 metrics.csv / summary.json）。
"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
plt.rcParams["axes.unicode_minus"] = False


def load(directory):
    directory = Path(directory)
    rows = list(csv.DictReader((directory / "metrics.csv").open(encoding="utf-8-sig")))
    summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
    return rows, summary


def series(rows, field, cast=float):
    return [cast(row[field]) for row in rows]


def time_axis(rows):
    return [float(row["time_sec"]) for row in rows]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--group1", required=True)
    parser.add_argument("--out", default=str(Path(__file__).parent / "figures"))
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    base_rows, base_sum = load(args.baseline)
    g1_rows, g1_sum = load(args.group1)
    tb, tg = time_axis(base_rows), time_axis(g1_rows)

    # ---- 图 1：两处合流瓶颈速度 + VSL 阶梯 ----
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for ax, edge, title in ((axes[0], "main_merge1", "合流段 1 平均速度"),
                            (axes[1], "main_merge2", "合流段 2 平均速度")):
        ax.plot(tb, [v * 3.6 for v in series(base_rows, f"{edge}_speed")],
                label="基线", color="#8b949e", linewidth=1.2)
        ax.plot(tg, [v * 3.6 for v in series(g1_rows, f"{edge}_speed")],
                label="第 1 组", color="#58a6ff", linewidth=1.2)
        ax.set_ylabel("km/h")
        ax.set_title(title)
        ax.grid(alpha=.3)
        ax.legend(loc="upper right")
    axes[2].step(tg, series(g1_rows, "vsl_1_mps"), where="post",
                 label="VSL 1", color="#f0883e")
    axes[2].step(tg, series(g1_rows, "vsl_2_mps"), where="post",
                 label="VSL 2", color="#a371f7")
    axes[2].set_ylabel("m/s")
    axes[2].set_title("第 1 组 VSL 阶梯指令")
    axes[2].grid(alpha=.3)
    axes[2].legend(loc="upper right")
    axes[2].set_xlabel("仿真时间 (s)")
    fig.suptitle("瓶颈速度与 VSL 阶梯（seed42 / CAV 40% / 正常）")
    fig.tight_layout()
    fig.savefig(out / "fig1_bottleneck_vsl.png", dpi=140)
    plt.close(fig)

    # ---- 图 2：匝道信号与排队 ----
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for ax, ramp, title in ((axes[0], "ramp1", "匝道 1"),
                            (axes[1], "ramp2", "匝道 2")):
        ax.plot(tb, series(base_rows, f"{ramp}_app_vehicle_count"),
                label="基线排队", color="#8b949e", linewidth=1.2)
        ax.plot(tg, series(g1_rows, f"{ramp}_app_vehicle_count"),
                label="第 1 组排队", color="#58a6ff", linewidth=1.2)
        ax.set_ylabel("在场车辆数")
        ax.set_title(f"{title}入口段排队")
        ax.grid(alpha=.3)
        ax.legend(loc="upper right")
    # 信号状态映射为台阶
    for ax, meter in zip(axes, ("ramp1_meter", "ramp2_meter")):
        states = series(g1_rows, meter, str)
        levels = [1.0 if s == "G" else 0.0 for s in states]
        ax.step(tg, levels, where="post", color="#3fb950", alpha=.5,
                label="第 1 组灯色(G=1)")
        ax.set_ylim(-0.2, None)
    axes[1].set_xlabel("仿真时间 (s)")
    fig.suptitle("匝道排队与信号控制（seed42 / CAV 40% / 正常）")
    fig.tight_layout()
    fig.savefig(out / "fig2_ramp_metering.png", dpi=140)
    plt.close(fig)

    # ---- 图 3：在网车辆 / 入口等待 / 平顺性 ----
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    axes[0].plot(tb, series(base_rows, "active_vehs"), label="基线", color="#8b949e")
    axes[0].plot(tg, series(g1_rows, "active_vehs"), label="第 1 组", color="#58a6ff")
    axes[0].plot(tb, series(base_rows, "entry_waiting_vehs"), label="基线·入口等待",
                 color="#8b949e", linestyle="--", linewidth=1)
    axes[0].plot(tg, series(g1_rows, "entry_waiting_vehs"), label="第 1 组·入口等待",
                 color="#58a6ff", linestyle="--", linewidth=1)
    axes[0].set_ylabel("车辆数")
    axes[0].set_title("在网车辆与入口等待")
    axes[0].grid(alpha=.3)
    axes[0].legend(loc="upper right")
    axes[1].plot(tb, series(base_rows, "speed_std_mps"), label="基线", color="#8b949e")
    axes[1].plot(tg, series(g1_rows, "speed_std_mps"), label="第 1 组", color="#58a6ff")
    axes[1].set_ylabel("m/s")
    axes[1].set_title("全网速度标准差（震荡平顺）")
    axes[1].grid(alpha=.3)
    axes[1].legend(loc="upper right")
    axes[2].plot(tb, series(base_rows, "hard_braking_events_total"),
                 label="基线", color="#8b949e")
    axes[2].plot(tg, series(g1_rows, "hard_braking_events_total"),
                 label="第 1 组", color="#58a6ff")
    axes[2].set_ylabel("累计急刹次数")
    axes[2].set_title("累计急刹事件")
    axes[2].grid(alpha=.3)
    axes[2].legend(loc="upper right")
    axes[2].set_xlabel("仿真时间 (s)")
    fig.suptitle("运行状态与平顺性（seed42 / CAV 40% / 正常）")
    fig.tight_layout()
    fig.savefig(out / "fig3_state_smoothness.png", dpi=140)
    plt.close(fig)

    # ---- 单轮指标对照 ----
    keys = ("tts_veh_h", "total_delay_veh_s", "throughput_veh_h",
            "speed_std_mean_mps", "hard_braking_per_1000_departed",
            "latency_mean_ms", "latency_p95_ms", "latency_max_ms")
    print(f"{'指标':<28}{'基线':>16}{'第 1 组':>16}")
    for key in keys:
        print(f"{key:<28}{base_sum[key]:>16.4f}{g1_sum[key]:>16.4f}")
    print(f"{'cleared':<28}{str(base_sum['cleared']):>16}{str(g1_sum['cleared']):>16}")
    print(f"{'collision/teleport':<28}"
          f"{base_sum['collision_events']}/{base_sum['teleport_events']:>14}"
          f"{g1_sum['collision_events']}/{g1_sum['teleport_events']:>14}")
    print(f"图片输出：{out}")


if __name__ == "__main__":
    main()
