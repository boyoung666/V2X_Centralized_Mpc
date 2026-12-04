"""SUMO 环境发现及公共观测 / 执行接口，无学生控制算法。"""
import importlib.util
import math
import os
import shutil
import sys
from collections import defaultdict, deque
from pathlib import Path

from config import Config


def resolve_sumo_binary(gui=False, explicit=None):
    name = "sumo-gui" if gui else "sumo"
    suffix = ".exe" if os.name == "nt" else ""
    if explicit:
        candidate = shutil.which(str(explicit))
        if not candidate:
            raise FileNotFoundError(f"无法找到 SUMO 程序：{explicit}")
        return configure_sumo_home(candidate)
    if os.environ.get("SUMO_HOME"):
        candidate = Path(os.environ["SUMO_HOME"].strip('"')) / "bin" / (name + suffix)
        if not candidate.is_file():
            raise FileNotFoundError(f"SUMO_HOME 下未找到 {name}{suffix}：{candidate}。请填写包含 bin 和 tools 的安装根目录。")
        return configure_sumo_home(candidate)
    candidates = []
    if os.name == "nt":
        for variable in ("ProgramFiles", "ProgramFiles(x86)"):
            if os.environ.get(variable):
                base = Path(os.environ[variable])
                candidates.extend(root / "bin" / (name + suffix) for root in (base / "Eclipse" / "Sumo", base / "Sumo"))
    # 保留教师现有环境的兼容入口；学生默认使用独立 Windows SUMO 安装。
    spec = importlib.util.find_spec("sumo")
    if spec and spec.origin:
        candidates.append(Path(spec.origin).parent / "bin" / (name + suffix))
    for candidate in candidates:
        if candidate.is_file():
            return configure_sumo_home(candidate)
    binary = shutil.which(name)
    if binary:
        return configure_sumo_home(binary)
    raise FileNotFoundError("未找到 SUMO。请安装 Windows 64 位 SUMO，并将 SUMO_HOME 设置为包含 bin 和 tools 的安装根目录。")


def configure_sumo_home(binary):
    root = Path(binary).resolve().parent.parent
    if (root / "data" / "xsd").is_dir():
        os.environ["SUMO_HOME"] = str(root)
    if os.name == "nt":
        # 直接调用 Conda 的 python.exe 时也补齐该进程的依赖路径；不改系统 PATH。
        locations = (Path(binary).resolve().parent, Path(sys.prefix) / "Library" / "bin")
        prefix = [str(path) for path in locations if path.is_dir()]
        previous = os.environ.get("PATH", "").split(os.pathsep)
        seen = {os.path.normcase(path) for path in prefix}
        os.environ["PATH"] = os.pathsep.join(prefix + [path for path in previous
                                                         if os.path.normcase(path) not in seen])
    return str(binary)


def load_traci():
    # 官方 Windows SUMO 自带 tools/traci，无需依赖 Anaconda 或重复安装 SUMO。
    root = os.environ.get("SUMO_HOME")
    tools = Path(root.strip('"')) / "tools" if root else None
    if tools and (tools / "traci" / "__init__.py").is_file() and str(tools) not in sys.path:
        sys.path.insert(0, str(tools))
    try:
        import traci
        return traci
    except ImportError as error:
        raise RuntimeError(f"当前 Python ({sys.executable}) 无法加载 TraCI。请检查 SUMO_HOME/tools，或运行 python -m pip install -r requirements.txt。") from error


def find_neighbors(states, radius=Config.COMM_RANGE, query_ids=None):
    cells = defaultdict(list)
    for vid, state in states.items():
        cells[(math.floor(state["x"] / radius), math.floor(state["y"] / radius))].append(vid)
    result = {}
    for vid in states if query_ids is None else query_ids:
        state = states[vid]
        cx, cy = math.floor(state["x"] / radius), math.floor(state["y"] / radius)
        neighbors = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for other in cells.get((cx + dx, cy + dy), ()):
                    if other != vid and math.hypot(state["x"] - states[other]["x"],
                                                  state["y"] - states[other]["y"]) <= radius:
                        neighbors.append(other)
        result[vid] = sorted(neighbors)
    return result


class ObservationCollector:
    def __init__(self, connection, step_length):
        self.api, self.step_length = connection, step_length
        self.tc = load_traci().constants
        self.lanes = {lane: {"edge": connection.lane.getEdgeID(lane),
                             "length": connection.lane.getLength(lane),
                             "default_speed": connection.lane.getMaxSpeed(lane)}
                      for lane in connection.lane.getIDList()}
        self.vsl_lanes = {vsl: tuple(connection.variablespeedsign.getLanes(vsl))
                          for vsl in Config.VSL_IDS}
        self.edge_lanes = {edge: tuple(lane for lane, info in self.lanes.items()
                                      if info["edge"] == edge) for edge in Config.EDGES}
        self.network_info = {"lanes": self.lanes, "vsl_lanes": self.vsl_lanes,
                             "edge_lanes": self.edge_lanes, "communication_range_m": Config.COMM_RANGE,
                             "merge_edges": ("main_merge1", "main_merge2")}
        self.windows = {group: deque(maxlen=max(1, round(Config.DETECTOR_WINDOW / step_length)))
                        for group in Config.LOOP_GROUPS}
        tc = self.tc
        self.vehicle_variables = (tc.VAR_TYPE, tc.VAR_SPEED, tc.VAR_ACCELERATION,
                                  tc.VAR_POSITION, tc.VAR_LANE_ID,
                                  tc.VAR_LANEPOSITION, tc.VAR_ROAD_ID, tc.VAR_LANE_INDEX, tc.VAR_LENGTH)
        for edge in Config.EDGES:
            connection.edge.subscribe(edge, (tc.LAST_STEP_VEHICLE_NUMBER,
                                             tc.LAST_STEP_MEAN_SPEED,
                                             tc.LAST_STEP_VEHICLE_HALTING_NUMBER))

    def collect(self):
        api, tc = self.api, self.tc
        for vid in api.simulation.getDepartedIDList():
            api.vehicle.subscribe(vid, self.vehicle_variables)
        raw = api.vehicle.getAllSubscriptionResults()
        states, cav_states = {}, {}
        for vid in api.vehicle.getIDList():
            data = raw[vid]
            lane = data[tc.VAR_LANE_ID]
            x, y = data[tc.VAR_POSITION]
            info = {"x": x, "y": y, "speed": data[tc.VAR_SPEED],
                    "acceleration": data[tc.VAR_ACCELERATION], "type": data[tc.VAR_TYPE],
                    "lane": lane, "edge": data[tc.VAR_ROAD_ID],
                    "lane_index": data[tc.VAR_LANE_INDEX],
                    "lane_position": data[tc.VAR_LANEPOSITION],
                    "lane_length": self.lanes[lane]["length"], "length": data[tc.VAR_LENGTH]}
            states[vid] = info
            if data[tc.VAR_TYPE].split("@")[0] == "CAV":
                info = dict(info)
                info["leader"] = api.vehicle.getLeader(vid, 100.0)
                info["leader_speed"] = (api.vehicle.getSpeed(info["leader"][0])
                                        if info["leader"] else None)
                info["allowed_speed"] = api.vehicle.getAllowedSpeed(vid)
                cav_states[vid] = info
        loop_data = {}
        for group, detectors in Config.LOOP_GROUPS.items():
            occupancy, speed_sum, weight = 0.0, 0.0, 0
            for detector in detectors:
                count = api.inductionloop.getLastStepVehicleNumber(detector)
                speed = api.inductionloop.getLastStepMeanSpeed(detector)
                occupancy += api.inductionloop.getLastStepOccupancy(detector)
                if count and speed >= 0:
                    speed_sum += speed * count
                    weight += count
            window = self.windows[group]
            window.append((occupancy / len(detectors), speed_sum, weight))
            total_weight = sum(item[2] for item in window)
            loop_data[group] = {"occupancy": sum(item[0] for item in window) / len(window),
                                "speed": sum(item[1] for item in window) / total_weight if total_weight else -1.0,
                                "valid": total_weight > 0, "vehicle_count": weight,
                                "window_sec": len(window) * self.step_length}
        edge_data = {}
        for edge, data in api.edge.getAllSubscriptionResults().items():
            length = sum(self.lanes[lane]["length"] for lane in self.edge_lanes[edge])
            count = data[tc.LAST_STEP_VEHICLE_NUMBER]
            edge_data[edge] = {"speed": data[tc.LAST_STEP_MEAN_SPEED], "vehicle_count": count,
                               "halting_count": data[tc.LAST_STEP_VEHICLE_HALTING_NUMBER],
                               "density_veh_km_lane": count / (length / 1000.0)}
        meter_states = {meter: api.trafficlight.getRedYellowGreenState(meter)
                        for meter in Config.RAMP_METER_IDS}
        observations = {"sim_time": api.simulation.getTime(), "step_length": self.step_length,
                        "cav_states": cav_states, "loop_data": loop_data, "edge_data": edge_data,
                        "vsl_states": {vsl: api.lane.getMaxSpeed(lanes[0])
                                       for vsl, lanes in self.vsl_lanes.items()},
                        "meter_states": meter_states, "network_info": self.network_info,
                        "v2v_neighbors": find_neighbors(cav_states),
                        "ramp_data": {meter: {**edge_data[f"ramp{index}_app"], "signal": meter_states[meter]}
                                      for index, meter in enumerate(Config.RAMP_METER_IDS, 1)}}
        return observations, states


class ActionValidationError(ValueError):
    """控制动作格式或范围错误。"""


def finite_number(value, field):
    if isinstance(value, bool):
        raise ActionValidationError(f"{field} 必须是有限数值，不能是布尔值。")
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as error:
        raise ActionValidationError(f"{field} 必须是有限数值。") from error
    if not math.isfinite(result):
        raise ActionValidationError(f"{field} 不能是 NaN 或无穷大。")
    return result


class ActionExecutor:
    def __init__(self, connection, collector):
        self.api, self.collector = connection, collector
        self.skipped_lane_changes = 0
        self.skipped_stale_commands = 0

    def apply(self, actions, cav_states, incident_vehicle=None):
        if not isinstance(actions, dict):
            raise ActionValidationError("step_control 必须返回动作字典。")
        unknown = set(actions) - {"vsl_commands", "meter_commands", "cav_commands"}
        if unknown:
            raise ActionValidationError(f"未知动作类型：{sorted(unknown)}")
        normalized = {key: actions.get(key, {}) for key in ("vsl_commands", "meter_commands", "cav_commands")}
        for key, commands in normalized.items():
            if not isinstance(commands, dict):
                raise ActionValidationError(f"{key} 必须是字典。")
        vsl_targets, meter_targets, cav_targets = {}, {}, {}
        # 先完整校验再执行，避免格式错误时已经应用部分控制动作。
        for vsl, value in normalized["vsl_commands"].items():
            if vsl not in self.collector.vsl_lanes:
                raise ActionValidationError(f"未知 VSL：{vsl}")
            target = finite_number(value, f"VSL {vsl}")
            maximum = min(self.collector.lanes[lane]["default_speed"] for lane in self.collector.vsl_lanes[vsl])
            if not 0 < target <= maximum:
                raise ActionValidationError(f"{vsl} 速度应在 (0, {maximum}] m/s 内。")
            vsl_targets[vsl] = target
        for meter, state in normalized["meter_commands"].items():
            if meter not in Config.RAMP_METER_IDS or state not in ("G", "r", "y"):
                raise ActionValidationError(f"无效匝道信号动作：{meter}={state!r}")
            meter_targets[meter] = state
        for vid, command in normalized["cav_commands"].items():
            if not isinstance(command, dict) or set(command) - {"target_speed", "target_lane"}:
                raise ActionValidationError(f"车辆 {vid} 的命令格式错误。")
            if vid not in cav_states:
                if vid in self.api.vehicle.getIDList():
                    raise ActionValidationError(f"车辆 {vid} 不是可控制的 CAV。")
                self.skipped_stale_commands += 1
                continue
            target = {}
            if "target_speed" in command:
                speed = finite_number(command["target_speed"], f"车辆 {vid} 的速度")
                if speed != -1 and not 0 <= speed <= self.api.vehicle.getMaxSpeed(vid):
                    raise ActionValidationError(f"车辆 {vid} 速度应为 -1 或在车型限速范围内。")
                target["target_speed"] = speed
            if "target_lane" in command:
                lane = finite_number(command["target_lane"], f"车辆 {vid} 的车道索引")
                edge = cav_states[vid]["edge"]
                if lane != int(lane) or lane < 0:
                    raise ActionValidationError(f"车辆 {vid} 的车道索引必须是非负整数。")
                if not edge.startswith(":"):
                    if lane >= len(self.collector.edge_lanes[edge]):
                        raise ActionValidationError(f"车辆 {vid} 在 {edge} 上没有车道 {int(lane)}。")
                    target["target_lane"] = int(lane)
                else:
                    self.skipped_lane_changes += 1
            cav_targets[vid] = target
        for vsl, target in vsl_targets.items():
            for lane in self.collector.vsl_lanes[vsl]:
                self.api.lane.setMaxSpeed(lane, target)
        for meter, state in meter_targets.items():
            self.api.trafficlight.setRedYellowGreenState(meter, state)
        for vid, command in cav_targets.items():
            if vid == incident_vehicle:
                continue
            if "target_speed" in command:
                self.api.vehicle.setSpeed(vid, command["target_speed"])
            if "target_lane" in command:
                self.api.vehicle.changeLane(vid, command["target_lane"], Config.LANE_CHANGE_DURATION)


class Incident:
    def __init__(self, enabled, trigger_time, duration):
        self.enabled, self.trigger_time, self.duration = enabled, trigger_time, duration
        self.vehicle = None
        self.protected_vehicle = None
        self.actual_trigger_time = None

    def update(self, api, sim_time):
        if self.vehicle is not None:
            self.protected_vehicle = (self.vehicle if self.vehicle in api.vehicle.getIDList()
                                      and api.vehicle.getStops(self.vehicle) else None)
            return
        if not self.enabled or sim_time < self.trigger_time:
            return
        lane = Config.ACCIDENT_LANE
        edge, length = api.lane.getEdgeID(lane), api.lane.getLength(lane)
        for vid in api.lane.getLastStepVehicleIDs(lane):
            position, speed = api.vehicle.getLanePosition(vid), api.vehicle.getSpeed(vid)
            stop = position + speed * speed / (2 * api.vehicle.getDecel(vid)) + 10
            if stop < length - 5:
                api.vehicle.setStop(vid, edge, pos=stop, laneIndex=api.vehicle.getLaneIndex(vid), duration=self.duration)
                self.vehicle, self.actual_trigger_time = vid, sim_time
                self.protected_vehicle = vid
                print(f"[扰动] {sim_time:.1f}s：{vid} 在 {lane} 停驶 {self.duration:g}s。")
                return
