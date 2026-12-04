"""第 1 组：正式批测断点续跑工具（非框架文件）。

用途：正式批测（36 轮、约 10 小时）意外中断后，从中断处继续，
而不是重新创建批次——同一条件必须来自单次批测目录才能配对。

用法：
    python resume_formal.py                     # 默认续跑 results/formal 下最新批次
    python resume_formal.py <批次目录>           # 指定批次
    python resume_formal.py <批次目录> --dry-run # 只列出缺失轮次，不执行

幂等：每轮完成后其目录内会生成 summary.json；已完成的轮次自动跳过，
因此本脚本可以反复执行（再次中断后再跑一次即可）。全部轮次完成后
重写 comparison.csv 并重新汇总 metric_comparison/。
"""
import argparse
import csv
import json
import sys
from pathlib import Path

from config import Config
from controllers import CONTROLLERS
from evaluation import DRAIN_DURATION, DURATION, write_report
from run_simulation import SimulationOptions, run_simulation

# 与 run_experiments.py 保持一致的逐轮原始指标字段
FIELDS = ("controller", "controller_key", "seed", "cav_penetration", "accident_enabled",
          "accident_requested_time", "accident_duration_sec", "accident_actual_time", "accident_lane",
          "demand_duration_sec", "drain_duration_sec", "step_length_sec", "sumo_version", "scenario_sha256",
          "algorithm_implemented", "valid_for_comparison", "scheduled_vehicles", "completed_vehicles",
          "cleared", "tts_veh_h", "total_delay_veh_s", "throughput_veh_h", "speed_std_mean_mps",
          "hard_braking_events", "hard_braking_per_1000_departed", "latency_mean_ms", "latency_p95_ms",
          "latency_max_ms", "collision_events", "teleport_events", "demand_sha256", "output_directory")


def latest_batch(root: Path) -> Path:
    batches = sorted(root.glob("batch_*"))
    if not batches:
        raise SystemExit(f"未找到批测目录：{root}")
    return batches[-1]


def load_summaries(batch: Path):
    """扫描批次内全部 summary.json，按条件键去重（保留最早）。"""
    done = {}
    for path in sorted(batch.rglob("summary.json")):
        summary = json.loads(path.read_text(encoding="utf-8"))
        key = (summary["controller_key"], summary["seed"],
               summary["cav_penetration"], summary["accident_enabled"])
        if key in done:
            print(f"[警告] 重复条件已存在，忽略：{path.parent.name}（{key}）", file=sys.stderr)
            continue
        done[key] = summary
    return done


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", nargs="?", type=Path, help="批测目录（默认 results/formal 下最新）")
    parser.add_argument("--dry-run", action="store_true", help="只列出缺失轮次")
    args = parser.parse_args()

    batch = args.batch or latest_batch(Config.OUTPUT_DIR / "formal")
    plan_path = batch / "batch_plan.json"
    if not plan_path.is_file():
        raise SystemExit(f"缺少批测计划：{plan_path}")
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    print(f"批次：{batch}")
    print(f"计划：{plan['controllers']} × {len(plan['cases'])} 条件 = {plan['expected_runs']} 轮")

    done = load_summaries(batch)
    print(f"已完成：{len(done)} 轮")

    missing = []
    for case in plan["cases"]:
        for name in plan["controllers"]:
            key = (name, case["seed"], case["cav_penetration"], case["accident_enabled"])
            if key not in done:
                missing.append((name, case))
    print(f"缺失：{len(missing)} 轮")
    for name, case in missing:
        print(f"  {name} | seed={case['seed']} CAV={case['cav_penetration']:g} "
              f"accident={case['accident_enabled']}")
    if args.dry_run:
        return 0 if not missing else 2
    if not missing:
        if len(done) == plan["expected_runs"]:
            finalize(batch, plan, done)
        return 0

    for index, (name, case) in enumerate(missing, 1):
        print(f"[续跑 {index}/{len(missing)}] {name} | seed={case['seed']} "
              f"CAV={case['cav_penetration']:g} accident={case['accident_enabled']}", flush=True)
        options = SimulationOptions(duration=DURATION, drain_duration=DRAIN_DURATION,
                                    seed=case["seed"], penetration=case["cav_penetration"],
                                    accident=case["accident_enabled"], output_dir=batch)
        run_simulation(CONTROLLERS[name](), options)

    done = load_summaries(batch)
    print(f"全部轮次完成：{len(done)}/{plan['expected_runs']}")
    if len(done) < plan["expected_runs"]:
        finalize(batch, plan, done)
        raise SystemExit("仍有缺失轮次（上一轮运行异常），可再次执行本脚本续跑。")
    finalize(batch, plan, done)
    return 0


def finalize(batch: Path, plan: dict, done: dict):
    """重写 comparison.csv（与原格式一致）并重新汇总 metric_comparison/。"""
    rows = [done[key] for key in sorted(done, key=lambda k: (str(k[0]), k[1], k[2], k[3]))]
    with (batch / "comparison.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        for summary in rows:
            writer.writerow({field: summary[field] for field in FIELDS})
    status = write_report(rows, batch / "metric_comparison", plan["seeds"], plan)
    print(f"comparison.csv 已重写（{len(rows)} 行）")
    print(f"配对汇总：{batch / 'metric_comparison'} | 有效配对={status['valid_pairs']} | "
          f"缺失={len(status['missing_runs'])}")


if __name__ == "__main__":
    raise SystemExit(main())
