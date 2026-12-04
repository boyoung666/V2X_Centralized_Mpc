"""学生只修改 controllers/group*.py；此文件负责完整仿真与评测。"""
import argparse
import csv
import hashlib
import importlib.metadata
import inspect
import json
import math
import subprocess
import sys
import time
import uuid
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from xml.etree import ElementTree as ET

from config import Config
from controllers import CONTROLLERS
from demand import generate_demand
from distributed_runtime import DistributedControllerBase, DistributedDispatcher
from metrics import Metrics
from sumo_runtime import ActionExecutor, Incident, ObservationCollector, load_traci, resolve_sumo_binary


@dataclass
class SimulationOptions:
    gui: bool = Config.USE_GUI
    duration: float = Config.DEMAND_DURATION
    drain_duration: float = Config.DRAIN_DURATION
    step_length: float = Config.SIM_STEP
    seed: int = Config.SEED
    penetration: float = Config.CAV_PENETRATION
    output_dir: Path = Config.OUTPUT_DIR
    sumo_binary: str | None = None
    accident: bool = Config.ACCIDENT_TEST
    accident_time: float = Config.ACCIDENT_TRIGGER_STEP * Config.SIM_STEP
    accident_duration: float = Config.ACCIDENT_DURATION

    def validate(self):
        if not math.isfinite(self.duration) or not 0 < self.duration <= 1800:
            raise ValueError("--duration 必须在 (0, 1800] 秒内。")
        if not math.isfinite(self.drain_duration) or self.drain_duration < 0:
            raise ValueError("--drain-duration 必须是非负秒数。")
        if self.step_length != Config.SIM_STEP:
            raise ValueError("课程统一步长为 0.1s，以保证三组周期与评测一致。")
        if not math.isfinite(self.penetration) or not 0 <= self.penetration <= 1:
            raise ValueError("--penetration 必须在 [0, 1] 内。")
        if self.accident and (not math.isfinite(self.accident_time) or
                              not 0 <= self.accident_time < self.duration or
                              not math.isfinite(self.accident_duration) or self.accident_duration <= 0):
            raise ValueError("扰动开始时间应在需求时段内，停驶时长应为正数。")


def check_environment():
    print(f"Python: {sys.executable}")
    resolve_sumo_binary()
    traci = load_traci()
    print(f"TraCI: {traci.__file__}")
    for package in ("traci", "sumolib"):
        try:
            print(f"{package}: {importlib.metadata.version(package)}")
        except importlib.metadata.PackageNotFoundError:
            print(f"{package}: 使用 SUMO 自带 tools，未注册 pip 包")
    for gui in (False, True):
        binary = resolve_sumo_binary(gui)
        result = subprocess.run([binary, "--version"], capture_output=True, text=True,
                                encoding="utf-8", errors="replace", timeout=30, check=True)
        print(f"{'SUMO GUI' if gui else 'SUMO'}: {binary}")
        print(result.stdout.splitlines()[0])
    for path in (Config.SUMO_CFG, Config.ROUTE_TEMPLATE, Config.NET_DIR / "corridor.net.xml",
                 Config.NET_DIR / "corridor.add.xml"):
        ET.parse(path)
    print("环境自检通过。")


def run_simulation(controller, options=None):
    options = options or SimulationOptions()
    options.validate()
    binary = resolve_sumo_binary(options.gui, options.sumo_binary)
    traci = load_traci()
    # 公共框架和场景指纹不包含学生 group 文件，便于核对不同算法使用相同条件。
    common_files = ("config.py", "base_controller.py", "demand.py", "metrics.py", "sumo_runtime.py",
                    "distributed_runtime.py", "run_simulation.py", "network/corridor.net.xml",
                    "network/corridor.rou.xml", "network/corridor.add.xml", "network/corridor.sumocfg")
    scenario_hash = hashlib.sha256()
    for name in common_files:
        scenario_hash.update(name.encode("utf-8"))
        scenario_hash.update((Config.BASE_DIR / name).read_bytes())
    identifier = datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:6]
    directory = Path(options.output_dir).resolve() / f"{controller.name}_seed{options.seed}_p{options.penetration:g}_{identifier}"
    directory.mkdir(parents=True, exist_ok=False)
    routes = directory / "demand.rou.xml"
    demand = generate_demand(Config.ROUTE_TEMPLATE, routes, options.duration, options.penetration, options.seed)
    extra = ET.parse(Config.NET_DIR / "corridor.add.xml")
    for detector in extra.getroot().findall("inductionLoop"):
        detector.set("file", str(directory / "detectors.xml"))
    extra.write(directory / "runtime.add.xml", encoding="utf-8", xml_declaration=True)
    tripinfo = directory / "tripinfo.xml"
    command = [binary, "-c", str(Config.SUMO_CFG), "--route-files", str(routes),
               "--additional-files", str(directory / "runtime.add.xml"),
               "--step-length", str(options.step_length), "--seed", str(options.seed),
               "--step-method.ballistic", "true",
               "--end", str(options.duration + options.drain_duration),
               "--route-steps", "0", "--no-step-log", "true",
               "--tripinfo-output", str(tripinfo), "--tripinfo-output.write-unfinished", "true",
               "--error-log", str(directory / "sumo_warnings.log")]
    if options.gui:
        command += ["--start", "--quit-on-end"]
    label = "course_" + uuid.uuid4().hex
    api = None
    sumo_version = None
    initialize_called = False
    records = []
    metrics = Metrics(demand["planned_departures"], options.duration, options.step_length)
    incident = Incident(options.accident, options.accident_time, options.accident_duration)
    dispatcher = DistributedDispatcher(controller) if isinstance(controller, DistributedControllerBase) else None
    try:
        traci.start(command, label=label, doSwitch=False)
        api = traci.getConnection(label)
        sumo_version = api.getVersion()[1]
        collector = ObservationCollector(api, options.step_length)
        executor = ActionExecutor(api, collector)
        controller.simulation_step_length = options.step_length
        controller.network_info = deepcopy(collector.network_info)
        initialize_called = True
        controller.initialize()
        print(f"[开始] {controller.name} | seed={options.seed} | CAV={options.penetration:.0%} | 需求={demand['total_vehicles']} 辆")
        max_steps = math.ceil((options.duration + options.drain_duration) / options.step_length)
        for step in range(1, max_steps + 1):
            if api.simulation.getMinExpectedNumber() == 0:
                break
            api.simulationStep()
            now = api.simulation.getTime()
            incident.update(api, now)
            observations, states = collector.collect()
            if dispatcher is not None:
                actions = dispatcher.step(step, observations, states)
                latency = dispatcher.decision_latency_ms
            else:
                started = time.perf_counter()
                actions = controller.step_control(step, observations)
                latency = (time.perf_counter() - started) * 1000
            executor.apply(actions, observations["cav_states"], incident.protected_vehicle)
            row = metrics.update(api, states, latency)
            if step % Config.LOG_INTERVAL == 0 or step == max_steps:
                for edge in ("main_merge1", "main_merge2", "ramp1_app", "ramp2_app"):
                    for field in ("speed", "vehicle_count", "halting_count"):
                        row[f"{edge}_{field}"] = observations["edge_data"][edge][field]
                for vsl, speed in observations["vsl_states"].items():
                    row[f"{vsl}_mps"] = speed
                for meter, state in observations["meter_states"].items():
                    row[meter] = state
                records.append(row)
            if step % 3000 == 0:
                print(f"[进度] {now:.0f}s | 在网={metrics.active} | 入口等待={metrics.pending} | 完成={metrics.arrived}", flush=True)
    except BaseException as error:
        (directory / "failure.json").write_text(json.dumps({"controller": controller.name,
          "error": str(error), "simulation_time": metrics.sim_time}, ensure_ascii=False, indent=2), encoding="utf-8")
        raise
    finally:
        # 算法异常、初始化异常和 Ctrl+C 均关闭连接 / SUMO 进程。
        try:
            if api is not None:
                api.close()
        finally:
            if initialize_called:
                controller.finalize()
    summary = metrics.summary(tripinfo)
    summary.update({"controller": controller.name, "seed": options.seed,
                    "controller_key": next((key for key, cls in CONTROLLERS.items() if type(controller) is cls), None),
                    "scenario_sha256": scenario_hash.hexdigest(), "sumo_version": sumo_version,
                    "step_length_sec": options.step_length, "drain_duration_sec": options.drain_duration,
                    "accident_requested_time": options.accident_time if options.accident else None,
                    "accident_duration_sec": options.accident_duration if options.accident else None,
                    "accident_lane": Config.ACCIDENT_LANE if options.accident else None,
                    "algorithm_implemented": getattr(controller, "algorithm_implemented", True),
                    "cav_penetration": options.penetration, "route_counts": demand["route_counts"],
                    "demand_sha256": demand["sha256"], "sumo_binary": binary,
                    "sumo_command": command, "output_directory": str(directory),
                    "accident_enabled": options.accident, "accident_vehicle": incident.vehicle,
                    "accident_actual_time": incident.actual_trigger_time,
                    "skipped_internal_lane_changes": executor.skipped_lane_changes,
                    "skipped_stale_commands": executor.skipped_stale_commands})
    summary["valid_for_comparison"] = (summary["algorithm_implemented"] and summary["cleared"] and summary["collision_events"] == 0
                                        and summary["teleport_events"] == 0
                                        and (not options.accident or incident.vehicle is not None))
    summary["information_model"] = "local_nodes" if dispatcher is not None else "global_observation"
    summary["latency_scope"] = "sum_of_node_decisions_per_step" if dispatcher is not None else "controller_step"
    # 算法指纹独立于公共场景指纹，便于区分修复前后的实验。
    controller_source = inspect.getsourcefile(type(controller))
    if controller_source and Path(controller_source).is_file():
        summary["controller_sha256"] = hashlib.sha256(Path(controller_source).read_bytes()).hexdigest()
    diagnostics = getattr(controller, "get_diagnostics", None)
    if callable(diagnostics):
        summary["controller_diagnostics"] = diagnostics()
    if dispatcher is not None:
        summary["distributed_interface"] = dispatcher.summary()
    (directory / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    with (directory / "metrics.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        if records:
            writer = csv.DictWriter(stream, fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
    print(f"[结果] TTS={summary['tts_veh_h']:.2f} veh·h | 吞吐={summary['throughput_veh_h']:.1f} veh/h | 急刹={summary['hard_braking_events']} 次")
    print(f"[状态] 完成={summary['completed_vehicles']}/{summary['scheduled_vehicles']} | 碰撞={summary['collision_events']} | 传送={summary['teleport_events']} | 排空={summary['cleared']}")
    print(f"[文件] {directory}")
    return summary


def main():
    parser = argparse.ArgumentParser(description="车路协同课程统一仿真；学生只需编辑自己组的控制器。")
    parser.add_argument("--controller", choices=CONTROLLERS, default="baseline")
    parser.add_argument("--gui", action="store_true", help="打开 SUMO GUI 并自动开始")
    parser.add_argument("--duration", type=float, default=Config.DEMAND_DURATION)
    parser.add_argument("--drain-duration", type=float, default=Config.DRAIN_DURATION)
    parser.add_argument("--seed", type=int, default=Config.SEED)
    parser.add_argument("--penetration", type=float, default=Config.CAV_PENETRATION)
    parser.add_argument("--output-dir", type=Path, default=Config.OUTPUT_DIR)
    parser.add_argument("--sumo-binary", help="显式指定原生 SUMO 程序路径")
    parser.add_argument("--accident", action="store_true")
    parser.add_argument("--accident-time", type=float, default=600.0)
    parser.add_argument("--accident-duration", type=float, default=300.0)
    parser.add_argument("--check", action="store_true", help="只检查环境，不启动仿真")
    args = parser.parse_args()
    try:
        if args.check:
            check_environment()
        else:
            options = SimulationOptions(**{key: value for key, value in vars(args).items()
                                          if key not in ("controller", "check")})
            run_simulation(CONTROLLERS[args.controller](), options)
    except KeyboardInterrupt:
        print("仿真已中止，SUMO 连接已清理。", file=sys.stderr)
        return 130
    except Exception as error:
        print(f"[错误] {type(error).__name__}: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
