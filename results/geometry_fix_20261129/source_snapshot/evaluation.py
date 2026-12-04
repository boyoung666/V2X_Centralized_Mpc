"""统一评测条件和逐条件指标比较，不计算加权分数或总排名。"""
import csv
import json
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path

SEEDS = (42, 43, 44)
PENETRATIONS = (.2, .4, .6)
DURATION = 1800.0
DRAIN_DURATION = 900.0
ACCIDENT_TIME = 600.0
ACCIDENT_DURATION = 300.0
ACCIDENT_LANE = "main_merge1_1"
CONDITION_FIELDS = ("seed", "cav_penetration", "accident_enabled", "demand_duration_sec",
                    "drain_duration_sec", "step_length_sec", "accident_requested_time",
                    "accident_duration_sec", "accident_lane", "demand_sha256",
                    "scenario_sha256", "sumo_version")
METRICS = {
    "tts_veh_h": "lower", "total_delay_veh_s": "lower", "throughput_veh_h": "higher",
    "speed_std_mean_mps": "lower", "hard_braking_per_1000_departed": "lower",
    "latency_mean_ms": None, "latency_p95_ms": None, "latency_max_ms": None,
}


def formal_cases():
    return [(seed, penetration, accident) for seed in SEEDS
            for penetration in PENETRATIONS for accident in (False, True)]


def condition_key(result):
    missing = [field for field in CONDITION_FIELDS if field not in result]
    if missing:
        raise ValueError(f"结果缺少条件字段：{missing}；请使用当前框架重新运行。")
    return tuple(result[field] for field in CONDITION_FIELDS)


def invalid_reason(result):
    if not result.get("algorithm_implemented"):
        return "algorithm_not_implemented"
    if not result.get("cleared") or result.get("completed_vehicles") != result.get("scheduled_vehicles"):
        return "not_cleared"
    if result.get("collision_events") or result.get("teleport_events"):
        return "collision_or_teleport"
    if result.get("accident_enabled") and result.get("accident_actual_time") is None:
        return "accident_not_triggered"
    if not result.get("valid_for_comparison"):
        return "invalid_result"
    return ""


def improvement(value, baseline, direction):
    if not baseline:
        return None  # 基线为 0 时百分比无定义，保留绝对指标。
    return (baseline - value if direction == "lower" else value - baseline) * 100.0 / baseline


def compare_results(results, expected_seeds=SEEDS):
    """匹配种子 / 渗透率 / 事故 / 指纹，完整种子集合才计算平均改善率。"""
    baselines = defaultdict(list)
    counts = Counter()
    for result in results:
        key = condition_key(result)
        if result.get("controller_key") == "baseline":
            baselines[key].append(result)
        else:
            counts[(result.get("controller_key"), key)] += 1
    rows = []
    for result in results:
        if result.get("controller_key") == "baseline":
            continue
        key = condition_key(result)
        row = {"controller": result.get("controller_key"), "seed": result["seed"],
               "cav_penetration": result["cav_penetration"],
               "scenario": "accident" if result["accident_enabled"] else "normal",
               "status": invalid_reason(result), "demand_sha256": result["demand_sha256"],
               "scenario_sha256": result["scenario_sha256"],
               "output_directory": result.get("output_directory", "")}
        candidates = baselines[key]
        baseline = candidates[0] if len(candidates) == 1 else None
        if not row["status"]:
            if not result.get("controller_key"):
                row["status"] = "unknown_controller"
            elif counts[(result["controller_key"], key)] > 1:
                row["status"] = "duplicate_algorithm_condition"
            elif not candidates:
                row["status"] = "missing_matching_baseline"
            elif len(candidates) > 1:
                row["status"] = "duplicate_baseline_condition"
            elif invalid_reason(baseline):
                row["status"] = "invalid_baseline"
            elif result["accident_enabled"] and abs(result["accident_actual_time"] - baseline["accident_actual_time"]) > result["step_length_sec"] + 1e-6:
                row["status"] = "accident_time_mismatch"
        row["status"] = row["status"] or "valid"
        row["baseline_output_directory"] = baseline.get("output_directory", "") if baseline else ""
        row["accident_actual_time"] = result.get("accident_actual_time")
        row["baseline_accident_actual_time"] = baseline.get("accident_actual_time") if baseline else None
        row["accident_vehicle"] = result.get("accident_vehicle")
        row["baseline_accident_vehicle"] = baseline.get("accident_vehicle") if baseline else None
        for metric, direction in METRICS.items():
            value = result[metric]
            reference = baseline[metric] if baseline else None
            if not math.isfinite(value) or reference is not None and not math.isfinite(reference):
                raise ValueError(f"{metric} 含非有限指标，不能比较。")
            row[metric], row["baseline_" + metric] = value, reference
            if direction:
                row[metric + "_improvement_pct"] = improvement(value, reference, direction) if row["status"] == "valid" else None
        rows.append(row)
    groups = defaultdict(list)
    for row in rows:
        groups[(row["controller"], row["cav_penetration"], row["scenario"])].append(row)
    aggregate = []
    for (controller, penetration, scenario), group in sorted(groups.items(), key=lambda item: str(item[0])):
        valid = [row for row in group if row["status"] == "valid"]
        complete = (len(group) == len(expected_seeds) and len(valid) == len(expected_seeds)
                    and {row["seed"] for row in valid} == set(expected_seeds))
        summary = {"controller": controller, "cav_penetration": penetration, "scenario": scenario,
                   "expected_seed_count": len(expected_seeds), "valid_seed_count": len(valid),
                   "complete": complete, "status": "complete" if complete else "incomplete"}
        for metric, direction in METRICS.items():
            fields = (metric, "baseline_" + metric)
            if direction:
                fields += (metric + "_improvement_pct",)
            for field in fields:
                values = [row[field] for row in valid if row[field] is not None]
                can_average = complete and len(values) == len(expected_seeds)
                summary[field + "_mean"] = statistics.mean(values) if can_average else None
                summary[field + "_std"] = statistics.stdev(values) if can_average and len(values) > 1 else 0.0 if can_average else None
        aggregate.append(summary)
    return rows, aggregate


def write_report(results, directory, expected_seeds=SEEDS, plan=None):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    rows, aggregate = compare_results(results, expected_seeds)
    for name, data in (("paired_metrics.csv", rows), ("aggregate_metrics.csv", aggregate)):
        with (directory / name).open("w", newline="", encoding="utf-8-sig") as stream:
            if data:
                writer = csv.DictWriter(stream, fieldnames=list(data[0]))
                writer.writeheader()
                writer.writerows(data)
    completed = {(result.get("controller_key"), result["seed"], result["cav_penetration"], result["accident_enabled"]) for result in results}
    missing = [{"controller": controller, **case} for controller in plan["controllers"] for case in plan["cases"]
               if (controller, case["seed"], case["cav_penetration"], case["accident_enabled"]) not in completed] if plan else []
    coverage = {"expected_seeds": list(expected_seeds), "baseline_runs": sum(result.get("controller_key") == "baseline" for result in results),
                "algorithm_runs": len(rows), "valid_pairs": sum(row["status"] == "valid" for row in rows),
                "complete_groups": sum(row["complete"] for row in aggregate),
                "status_counts": dict(Counter(row["status"] for row in rows)), "missing_runs": missing,
                "formal": bool(plan and plan.get("formal")), "weighted_score": False}
    (directory / "report_status.json").write_text(json.dumps(coverage, ensure_ascii=False, indent=2), encoding="utf-8")
    return coverage
