"""画一张"滚动预演窗口"示意图：说明 300 秒时域 vs 整段仿真时间的关系。

输出：report/figures/fig7_rolling_horizon.png
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
plt.rcParams["axes.unicode_minus"] = False

OUT = Path(__file__).parent / "figures" / "fig7_rolling_horizon.png"

# 场景需求分段（来自 network/corridor.rou.xml）
PHASES = [
    (0, 300, "低峰"),
    (300, 600, "匝道1高峰"),
    (600, 900, "匝道2高峰"),
    (900, 1200, "双高峰"),
    (1200, 1800, "低峰"),
]
DRAIN_END = 1878

fig, axes = plt.subplots(2, 1, figsize=(12, 5.6), height_ratios=[1.0, 1.7])

# 上图：整段仿真时间轴 + 需求分段
ax = axes[0]
for i, (b, e, name) in enumerate(PHASES):
    ax.axvspan(b, e, ymin=0.55, ymax=0.95,
               color="#dbe9f6" if i % 2 == 0 else "#c9dff0")
    ax.text((b + e) / 2, 0.75, name, ha="center", va="center", fontsize=9)
ax.axvspan(1800, DRAIN_END, ymin=0.55, ymax=0.95, color="#eeeeee")
ax.text((1800 + DRAIN_END) / 2, 0.75, "排空", ha="center", va="center", fontsize=9)
ax.annotate("", xy=(DRAIN_END, 0.25), xytext=(0, 0.25),
            arrowprops=dict(arrowstyle="<->", color="#333"))
ax.text(DRAIN_END / 2, 0.08, "整段仿真的横轴：约 0 ~ 1878 秒"
        "（1800 秒需求 + 排空，直到所有车驶离）",
        ha="center", va="bottom", fontsize=10)
ax.set_xlim(0, DRAIN_END + 20)
ax.set_ylim(0, 1)
ax.set_yticks([])
ax.set_xlabel("仿真时间（秒）", fontsize=10)
ax.set_title("结果图的横轴 = 整段仿真跑了多久；不是预测时域", fontsize=11)

# 下图：滚动窗口（每 300 秒画一个示例，实际是每秒滑动一次）
ax = axes[1]
for name, b, e, color in [("t=0", 0, 300, "#f7b267"),
                          ("t=300", 300, 600, "#f79d65"),
                          ("t=600", 600, 900, "#f4845f"),
                          ("t=900", 900, 1200, "#f27059"),
                          ("t=1200", 1200, 1500, "#f25c54")]:
    y = {"t=0": 5, "t=300": 4, "t=600": 3,
         "t=900": 2, "t=1200": 1}[name]
    ax.barh(y, 300, left=b, height=0.5, color=color, alpha=0.75,
            edgecolor="#444", linewidth=0.6)
    ax.text(b + 150, y + 0.38, f"{name} 时：往前看 {b}~{e} 秒（窗口 300 秒）",
            va="bottom", ha="center", fontsize=8.5)
ax.set_xlim(0, DRAIN_END + 20)
ax.set_ylim(0.4, 6.0)
ax.set_yticks([])
ax.set_xlabel("仿真时间（秒）", fontsize=10)
ax.set_title("每一次决定都往前看 300 秒（60 步 × 5 秒），只执行 1 秒，"
             "下一秒窗口整体右移 1 秒", fontsize=11)
ax.axvline(0, color="#333", lw=1)
ax.annotate("实际是每 1 秒滑动一次\n（这里为了看清，每 300 秒才画一个窗口）",
            xy=(1350, 5.62), xytext=(1120, 5.62), fontsize=9,
            arrowprops=dict(arrowstyle="->", color="#555"))

fig.tight_layout()
fig.savefig(OUT, dpi=150)
print("saved", OUT)
