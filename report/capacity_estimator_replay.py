"""离线复现 ACD 容量估计器：用基线 metrics.csv 的合流 count/speed 重放
_update_capacity 逻辑，观察两条件下的触发线走势。"""
import csv
import json
from pathlib import Path

BASE = Path(r"E:\v2x_control\results\formal_server")


def replay(label, directory):
    rows = list(csv.DictReader((Path(directory) / "metrics.csv").open(encoding="utf-8-sig")))
    ema = None
    window = []          # (t, ema)
    triggers = []
    QUAL_MAX, CEMA, WIN, FRAC, FLOOR = 20.0, 0.1, 600.0, 0.93, 5100.0
    for r in rows:
        t = float(r["time_sec"])
        k = float(r["main_merge1_vehicle_count"]) / 0.6   # 合流1: 0.6 lane-km
        v = float(r["main_merge1_speed"])
        while window and t - window[0][0] > WIN:
            window.pop(0)
        if 2.0 < k <= QUAL_MAX and v > 0:
            inst = k * v * 3.6 * 4          # 合流1 = 4 车道
            ema = inst if ema is None else CEMA * inst + (1 - CEMA) * ema
            window.append((t, ema))
        cap = max((f for _, f in window), default=0.0)
        trig = max(FLOOR, cap * FRAC)
        triggers.append((t, trig, cap))
    # 每 300s 打印
    print(f"== {label} ==")
    for a in range(0, 2100, 300):
        sel = [x for x in triggers if a <= x[0] < a + 300]
        if not sel:
            continue
        print(f"  {a:>4}-{a+300}: trigger={max(x[1] for x in sel):6.0f} "
              f"cap_est峰值={max(x[2] for x in sel):6.0f}")
    print(f"  全程 trigger: min={min(x[1] for x in triggers):.0f} max={max(x[1] for x in triggers):.0f}")


if __name__ == "__main__":
    import glob
    for tag, pattern in (
        ("p0.4 基线 seed42", "batch_20261120_015958_8888a4/Baseline*seed42_p0.4*"),
        ("p0.6 基线 seed44", "batch_20261120_015958_8888a4/Baseline*seed44_p0.6*"),
    ):
        hits = sorted(str(p) for p in BASE.glob(pattern + "*/summary.json"))
        # 选正常场景（accident 的 summary 里 accident_enabled=False）
        for h in hits:
            d = Path(h).parent
            s = json.loads((d / "summary.json").read_text(encoding="utf-8"))
            if not s["accident_enabled"]:
                replay(tag, d)
                break
        else:
            print("missing:", pattern)
