"""把分段 flow 转成固定车辆清单，各控制器面对相同的需求。"""
import copy
import hashlib
import math
import random
from pathlib import Path
from xml.etree import ElementTree as ET


def generate_demand(template, destination, duration, penetration, seed):
    if not math.isfinite(duration) or not 0 < duration <= 1800:
        raise ValueError("需求时长必须在 (0, 1800] 秒内；短时长用于截取场景调试。")
    if not math.isfinite(penetration) or not 0 <= penetration <= 1:
        raise ValueError("CAV 渗透率必须在 [0, 1] 内。")
    source = ET.parse(template).getroot()
    root = ET.Element("routes")
    for tag in ("vType", "route"):
        for element in source.findall(tag):
            root.append(copy.deepcopy(element))
    departures, cumulative = {}, {}
    for flow in sorted(source.findall("flow"), key=lambda item: (float(item.get("begin")), item.get("route"))):
        begin, end = float(flow.get("begin")), min(float(flow.get("end")), duration)
        rate = float(flow.get("vehsPerHour"))
        if rate <= 0 or begin >= end:
            continue
        interval = 3600.0 / rate
        route = flow.get("route")
        previous = cumulative.get(route, 0.0)
        total = previous + (end - begin) / interval
        bucket = departures.setdefault(route, [])
        for index in range(math.ceil(previous - 1e-9), math.ceil(total - 1e-9)):
            bucket.append((begin + max(0.0, index - previous) * interval, flow.get("departLane", "best")))
        cumulative[route] = total
    rng = random.Random(seed)
    vehicles, planned, counts = [], {}, {}
    for route, slots in sorted(departures.items()):
        slots.sort()
        cav_count = round(len(slots) * penetration)
        types = ["CAV"] * cav_count + ["HDV"] * (len(slots) - cav_count)
        rng.shuffle(types)
        counts[route] = {"total": len(slots), "cav": cav_count}
        for index, ((depart, lane), vehicle_type) in enumerate(zip(slots, types)):
            vehicle_id = f"{route}.{index:05d}"
            planned[vehicle_id] = depart
            vehicle = ET.Element("vehicle", id=vehicle_id, type=vehicle_type,
                                 route=route, depart=f"{depart:.6f}",
                                 departLane=lane, departSpeed="max")
            vehicles.append((depart, vehicle_id, vehicle))
    for _, _, vehicle in sorted(vehicles):
        root.append(vehicle)
    ET.indent(root, space="    ")
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(destination, encoding="utf-8", xml_declaration=True)
    return {"planned_departures": planned, "route_counts": counts,
            "sha256": hashlib.sha256(destination.read_bytes()).hexdigest(),
            "total_vehicles": len(planned)}
