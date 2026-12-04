"""统一评测口径：在网耗时 + 入口等待、吞吐、平顺性与控制计算时延。"""
import bisect
import math
from xml.etree import ElementTree as ET

from config import Config


def percentile(values, fraction):
    if not values:
        return 0.0
    values = sorted(values)
    position = (len(values) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    return values[lower] + (values[upper] - values[lower]) * (position - lower)


class Metrics:
    def __init__(self, planned_departures, demand_duration, step_length):
        self.planned_times = sorted(planned_departures.values())
        self.demand_duration, self.dt = demand_duration, step_length
        self.departed = self.arrived = self.arrived_in_window = 0
        self.network_tts = self.entry_wait_tts = 0.0
        self.hard_braking = 0
        self.previous_braking = set()
        self.previous_collisions = set()
        self.collisions = self.teleports = 0
        self.latencies = []
        self.std_sum = 0.0
        self.nonempty_steps = 0
        self.pending = self.active = 0
        self.sim_time = 0.0

    def update(self, api, states, latency_ms):
        self.sim_time = api.simulation.getTime()
        self.departed += api.simulation.getDepartedNumber()
        arrived = api.simulation.getArrivedNumber()
        self.arrived += arrived
        if self.sim_time <= self.demand_duration + 1e-7:
            self.arrived_in_window += arrived
        due = bisect.bisect_left(self.planned_times, self.sim_time - 1e-7)
        self.pending = max(0, due - self.departed)
        self.active = len(states)
        self.network_tts += self.active * self.dt
        self.entry_wait_tts += self.pending * self.dt
        speeds = [info["speed"] for info in states.values()]
        mean = sum(speeds) / len(speeds) if speeds else 0.0
        std = math.sqrt(sum((speed - mean) ** 2 for speed in speeds) / len(speeds)) if speeds else 0.0
        if speeds:
            self.std_sum += std
            self.nonempty_steps += 1
        braking = {vid for vid, info in states.items() if info["acceleration"] < Config.HARD_BRAKING_THRESHOLD}
        events = len(braking - self.previous_braking)
        self.hard_braking += events
        self.previous_braking = braking
        collisions = {(item.collider, item.victim) for item in api.simulation.getCollisions()}
        self.collisions += len(collisions - self.previous_collisions)
        self.previous_collisions = collisions
        self.teleports += api.simulation.getStartingTeleportNumber()
        self.latencies.append(latency_ms)
        return {"time_sec": round(self.sim_time, 6), "active_vehs": self.active,
                "entry_waiting_vehs": self.pending, "departed_total": self.departed,
                "arrived_total": self.arrived, "mean_speed_mps": mean,
                "speed_std_mps": std, "new_hard_braking_events": events,
                "hard_braking_events_total": self.hard_braking, "latency_ms": latency_ms,
                "tts_veh_s": self.network_tts + self.entry_wait_tts}

    def summary(self, tripinfo_path):
        time_loss = 0.0
        for trip in ET.parse(tripinfo_path).getroot().findall("tripinfo"):
            time_loss += float(trip.get("timeLoss", "0"))
        return {"simulated_seconds": self.sim_time,
                "demand_duration_sec": self.demand_duration,
                "scheduled_vehicles": len(self.planned_times),
                "departed_vehicles": self.departed, "completed_vehicles": self.arrived,
                "remaining_active_vehicles": self.active, "remaining_entry_vehicles": self.pending,
                "cleared": self.active == 0 and self.pending == 0 and self.arrived == len(self.planned_times),
                "network_tts_veh_s": self.network_tts,
                "entry_wait_tts_veh_s": self.entry_wait_tts,
                "tts_veh_h": (self.network_tts + self.entry_wait_tts) / 3600,
                "total_delay_veh_s": time_loss + self.entry_wait_tts,
                "throughput_veh_h": self.arrived_in_window * 3600 / self.demand_duration,
                "speed_std_mean_mps": self.std_sum / self.nonempty_steps if self.nonempty_steps else 0.0,
                "hard_braking_events": self.hard_braking,
                "hard_braking_per_1000_departed": self.hard_braking * 1000 / self.departed if self.departed else 0.0,
                "latency_mean_ms": sum(self.latencies) / len(self.latencies) if self.latencies else 0.0,
                "latency_p95_ms": percentile(self.latencies, 0.95),
                "latency_max_ms": max(self.latencies, default=0.0),
                "collision_events": self.collisions, "teleport_events": self.teleports}
