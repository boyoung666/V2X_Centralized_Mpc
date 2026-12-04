"""生成消融 / 参数扫描柱状图（读取 results/ 下各单轮 summary.json）。"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
plt.rcParams["axes.unicode_minus"] = False

RESULTS = Path(r"E:\v2x_control\results")

MODULES = [
    ("无干预基线", "Baseline_NoControl_seed42_p0.4_20261116_191923_ccfbb6"),
    ("仅配时", "Group1_Centralized_seed42_p0.4_20261116_204550_8d52d8"),
    ("仅 VSL", "Group1_Centralized_seed42_p0.4_20261116_205735_a9f8d4"),
    ("VSL+配时(12%)", "Group1_Centralized_seed42_p0.4_20261116_202133_522d84"),
    ("+ CAV速度引导", "Group1_Centralized_seed42_p0.4_20261116_202133_c7f111"),
    ("+ 让隙换道", "Group1_Centralized_seed42_p0.4_20261116_202133_8d144c"),
    ("配时16%+VSL(定稿)", "Group1_Centralized_seed42_p0.4_20261116_211146_cf0d72"),
]

PARAMS = [
    ("基线", "Baseline_NoControl_seed42_p0.4_20261116_191923_ccfbb6"),
    ("目标12%", "Group1_Centralized_seed42_p0.4_20261116_202133_522d84"),
    ("目标13%+保底400", "Group1_Centralized_seed42_p0.4_20261116_204550_bae22e"),
    ("目标14%", "Group1_Centralized_seed42_p0.4_20261116_211146_fda5d8"),
    ("目标14%+周期40", "Group1_Centralized_seed42_p0.4_20261116_211146_396959"),
    ("目标16%(定稿)", "Group1_Centralized_seed42_p0.4_20261116_211146_cf0d72"),
    ("目标16%+周期40", "Group1_Centralized_seed42_p0.4_20261116_213736_e95545"),
    ("新标定+16%", "Group1_Centralized_seed42_p0.4_20261116_213736_42bb70"),
    ("新标定+耦合", "Group1_Centralized_seed42_p0.4_20261116_212211_9cfc63"),
]


def load(directory):
    import json
    return json.loads((RESULTS / directory / "summary.json").read_text(encoding="utf-8"))


def draw(items, title, outfile):
    labels = [label for label, _ in items]
    tts, hb, thr = [], [], []
    for _, directory in items:
        s = load(directory)
        tts.append(s["tts_veh_h"])
        hb.append(s["hard_braking_events"])
        thr.append(s["throughput_veh_h"])
    x = range(len(labels))
    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    colors = ["#8b949e"] * (len(labels) - 1) + ["#3fb950"]
    axes[0].bar(x, tts, color=colors)
    axes[0].axhline(tts[0], color="#f0883e", linestyle="--", linewidth=1,
                    label=f"基线 {tts[0]:.2f}")
    axes[0].set_ylabel("TTS (veh·h)")
    axes[0].set_title(title + " —— TTS（越低越好）")
    axes[0].legend(loc="upper right")
    axes[0].grid(alpha=.3, axis="y")
    for i, v in enumerate(tts):
        axes[0].text(i, v + 0.4, f"{v:.2f}", ha="center", fontsize=9)
    axes[1].bar(x, hb, color=colors)
    axes[1].axhline(hb[0], color="#f0883e", linestyle="--", linewidth=1,
                    label=f"基线 {hb[0]:.0f}")
    axes[1].set_ylabel("急刹事件 (次)")
    axes[1].set_title("急刹事件（越低越好）")
    axes[1].legend(loc="upper right")
    axes[1].grid(alpha=.3, axis="y")
    axes[1].set_xticks(list(x))
    axes[1].set_xticklabels(labels, rotation=20, ha="right")
    fig.tight_layout()
    fig.savefig(outfile, dpi=140)
    plt.close(fig)
    print(f"saved {outfile}")


if __name__ == "__main__":
    out = Path(__file__).parent / "figures"
    out.mkdir(exist_ok=True)
    draw(MODULES, "模块消融（seed42 / CAV 40% / 正常）", out / "fig4_module_ablation.png")
    draw(PARAMS, "参数扫描（seed42 / CAV 40% / 正常）", out / "fig5_parameter_sweep.png")
