"""画 δ̂（拥堵时通行能力折扣）在一次运行内的在线收敛曲线。

数据来源：服务器上 seed42 / CAV40% / 正常 单轮运行，开启 G1_MPC_LOG=1 后
控制器每 60 秒打印一次 δ̂（logs/DH.log），最终 TTS=76.85（与正式批测一致）。
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
plt.rcParams["axes.unicode_minus"] = False

# (仿真时间 s, δ̂ 合流1, δ̂ 合流2)
DATA = [
    (60, 0.50, 0.50), (120, 0.51, 0.58), (180, 0.52, 0.67), (240, 0.55, 0.69),
    (300, 0.55, 0.74), (360, 0.85, 0.75), (420, 0.85, 0.77), (480, 0.85, 0.85),
    (540, 0.85, 0.85), (600, 0.85, 0.85), (660, 0.85, 0.85), (720, 0.84, 0.85),
    (780, 0.83, 0.85), (840, 0.82, 0.85), (900, 0.76, 0.85), (960, 0.85, 0.85),
    (1020, 0.85, 0.85), (1080, 0.85, 0.85), (1140, 0.85, 0.85), (1200, 0.85, 0.85),
    (1260, 0.85, 0.85), (1320, 0.85, 0.85), (1380, 0.80, 0.85), (1440, 0.81, 0.85),
    (1500, 0.82, 0.85), (1560, 0.81, 0.85), (1620, 0.81, 0.85), (1680, 0.80, 0.73),
    (1740, 0.77, 0.72), (1800, 0.77, 0.76), (1860, 0.77, 0.76),
]

OUT = Path(__file__).parent / "figures" / "fig8_drop_identification.png"

t = [d[0] for d in DATA]
m1 = [d[1] for d in DATA]
m2 = [d[2] for d in DATA]

fig, ax = plt.subplots(figsize=(10, 4.2))
ax.plot(t, m1, marker="o", ms=3.5, lw=1.6, label="合流区 1 的 $\\hat{\\delta}$")
ax.plot(t, m2, marker="s", ms=3.5, lw=1.6, label="合流区 2 的 $\\hat{\\delta}$")
ax.axhline(0.5, color="gray", ls="--", lw=1.2)
ax.text(20, 0.505, "初值 0.5（拍脑袋的假设）", color="gray", fontsize=9, va="bottom")
ax.axhline(0.85, color="#bbb", ls=":", lw=1.0)
ax.text(20, 0.845, "上界 0.85", color="#999", fontsize=8, va="top")
ax.set_xlabel("仿真时间（秒）", fontsize=10)
ax.set_ylabel("$\\hat{\\delta}$（拥堵时通行能力折扣）", fontsize=10)
ax.set_ylim(0.45, 0.90)
ax.set_title("$\\hat{\\delta}$ 在同一次运行中在线收敛：0.50 → 0.7~0.8（无需先跑一次标定）", fontsize=11)
ax.grid(alpha=0.3)
ax.legend(loc="lower right", fontsize=9)
fig.tight_layout()
fig.savefig(OUT, dpi=150)
print("saved", OUT)
