"""统一多种子批测与指标比较；学生无需修改。"""
import argparse
import csv
import json
import uuid
from datetime import datetime
from pathlib import Path

from config import Config
from controllers import CONTROLLERS
from evaluation import SEEDS, PENETRATIONS, DURATION, DRAIN_DURATION, formal_cases, write_report
from run_simulation import SimulationOptions, run_simulation


def build_cases(args):
    if args.formal:
        if (tuple(sorted(args.seeds)) != SEEDS or tuple(sorted(args.penetrations)) != PENETRATIONS
                or args.duration != DURATION or args.drain_duration != DRAIN_DURATION or args.accident):
            raise ValueError("--formal 固定种子42/43/44、渗透率20%/40%/60%、1800s需求及900s排空，并自动包含正常和事故；调试自定义条件请省略 --formal。")
        return formal_cases()
    return [(seed, penetration, args.accident) for seed in args.seeds for penetration in args.penetrations]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--controllers", nargs="+", choices=CONTROLLERS, default=["baseline"])
    parser.add_argument("--seeds", nargs="+", type=int, default=list(SEEDS))
    parser.add_argument("--penetrations", nargs="+", type=float, default=list(PENETRATIONS))
    parser.add_argument("--duration", type=float, default=DURATION)
    parser.add_argument("--drain-duration", type=float, default=DRAIN_DURATION)
    parser.add_argument("--accident", action="store_true")
    parser.add_argument("--formal", action="store_true", help="固定18个正式条件，两类场景，无GUI；自动加入基线")
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    try:
        cases = build_cases(args)
        if len(set(args.controllers)) != len(args.controllers):
            raise ValueError("控制器列表不能重复，以免产生重复基线或重复算法条件。")
        for seed, penetration, accident in cases:
            SimulationOptions(duration=args.duration, drain_duration=args.drain_duration,
                              seed=seed, penetration=penetration, accident=accident).validate()
    except ValueError as error:
        parser.error(str(error))
    if args.formal and "baseline" not in args.controllers:
        args.controllers.insert(0, "baseline")
    identifier = datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:6]
    root = args.output_dir or Config.OUTPUT_DIR / ("formal" if args.formal else "batch")
    directory = root / ("batch_" + identifier)
    directory.mkdir(parents=True, exist_ok=False)
    plan = {"formal": args.formal, "controllers": args.controllers, "seeds": sorted(set(args.seeds)),
            "cases": [{"seed": seed, "cav_penetration": penetration, "accident_enabled": accident}
                      for seed, penetration, accident in cases], "expected_runs": len(cases) * len(args.controllers),
            "weighted_score": False}
    (directory / "batch_plan.json").write_text(json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf-8")
    fields = ("controller", "controller_key", "seed", "cav_penetration", "accident_enabled",
              "accident_requested_time", "accident_duration_sec", "accident_actual_time", "accident_lane",
              "demand_duration_sec", "drain_duration_sec", "step_length_sec", "sumo_version", "scenario_sha256",
              "algorithm_implemented", "valid_for_comparison", "scheduled_vehicles", "completed_vehicles",
              "cleared", "tts_veh_h", "total_delay_veh_s", "throughput_veh_h", "speed_std_mean_mps",
              "hard_braking_events", "hard_braking_per_1000_departed", "latency_mean_ms", "latency_p95_ms",
              "latency_max_ms", "collision_events", "teleport_events", "demand_sha256", "output_directory")
    results, failures = [], []
    print(f"批测计划：{plan['expected_runs']} 轮 | {directory}", flush=True)
    with (directory / "comparison.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for seed, penetration, accident in cases:
            for name in args.controllers:
                print(f"[批测] {name} | seed={seed} CAV={penetration:.0%} accident={accident}", flush=True)
                options = SimulationOptions(duration=args.duration, drain_duration=args.drain_duration,
                                            seed=seed, penetration=penetration, accident=accident, output_dir=directory)
                try:
                    result = run_simulation(CONTROLLERS[name](), options)
                except Exception as error:
                    failures.append({"controller": name, "seed": seed, "cav_penetration": penetration,
                                     "accident_enabled": accident, "error": str(error)})
                    (directory / "failed_runs.json").write_text(json.dumps(failures, ensure_ascii=False, indent=2), encoding="utf-8")
                    print(f"[失败] {error}；保留失败记录并继续其余条件。", flush=True)
                    continue
                results.append(result)
                writer.writerow({field: result[field] for field in fields})
                stream.flush()
    status = write_report(results, directory / "metric_comparison", plan["seeds"], plan)
    print(f"批测汇总：{directory / 'comparison.csv'}")
    print(f"配对比较：{directory / 'metric_comparison'} | 有效配对={status['valid_pairs']} | 失败={len(failures)}")
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
