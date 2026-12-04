"""重新读取单次批测目录，导出逐条件指标比较；不生成百分制成绩。"""
import argparse
import json
from pathlib import Path

from evaluation import SEEDS, write_report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="单次批测运行目录，包含各轮 summary.json")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+")
    args = parser.parse_args()
    paths = sorted(args.directory.rglob("summary.json"))
    if not paths:
        parser.error("目录下没有 summary.json。")
    results = [json.loads(path.read_text(encoding="utf-8")) for path in paths]
    plan_path = args.directory / "batch_plan.json"
    plan = json.loads(plan_path.read_text(encoding="utf-8")) if plan_path.is_file() else None
    if plan and plan.get("formal") and args.seeds and sorted(args.seeds) != sorted(plan["seeds"]):
        parser.error("正式批次必须汇总计划中的全部种子，不能筛选子集。")
    seeds = args.seeds or (plan["seeds"] if plan else list(SEEDS))
    status = write_report(results, args.output_dir or args.directory / "metric_comparison", seeds, plan)
    print(json.dumps(status, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
