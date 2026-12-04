"""MPC 离线诊断：喂入典型高峰状态，检查优化器决策与代价结构。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controllers.group1_centralized import CentralizedController  # noqa: E402


def build_network_info():
    lanes = {}
    edge_lanes = {}
    spec = {"main_sec1": (3, 800.0, 27.78), "main_merge1": (4, 150.0, 27.78),
            "main_sec2": (3, 450.0, 27.78), "main_merge2": (4, 150.0, 27.78),
            "main_sec3": (3, 450.0, 27.78)}
    for edge, (n, length, speed) in spec.items():
        ids = []
        for i in range(n):
            lane = f"{edge}_{i}"
            lanes[lane] = {"edge": edge, "length": length, "default_speed": speed}
            ids.append(lane)
        edge_lanes[edge] = tuple(ids)
    return {"lanes": lanes, "edge_lanes": edge_lanes,
            "communication_range_m": 150.0, "merge_edges": ("main_merge1", "main_merge2")}


def peak_observation(t=950.0):
    def loop(group):
        return {"occupancy": 30.0, "speed": 8.0, "valid": True,
                "vehicle_count": 20, "window_sec": 10.0}
    edges = {
        "main_sec1": {"speed": 24.0, "vehicle_count": 42, "halting_count": 0,
                      "density_veh_km_lane": 14.0},
        "main_merge1": {"speed": 12.0, "vehicle_count": 40, "halting_count": 4,
                        "density_veh_km_lane": 45.0},
        "main_sec2": {"speed": 9.0, "vehicle_count": 45, "halting_count": 8,
                      "density_veh_km_lane": 38.0},
        "main_merge2": {"speed": 7.0, "vehicle_count": 36, "halting_count": 10,
                        "density_veh_km_lane": 55.0},
        "main_sec3": {"speed": 14.0, "vehicle_count": 30, "halting_count": 2,
                      "density_veh_km_lane": 30.0},
        "ramp1_app": {"speed": 5.0, "vehicle_count": 25, "halting_count": 18,
                      "density_veh_km_lane": 40.0},
        "ramp2_app": {"speed": 3.0, "vehicle_count": 38, "halting_count": 34,
                      "density_veh_km_lane": 60.0},
    }
    return {"sim_time": t, "step_length": 0.1,
            "loop_data": {g: loop(g) for g in
                          ("loop_upstream", "loop_bottleneck1", "loop_bottleneck2")},
            "edge_data": edges,
            "ramp_data": {"ramp1_meter": {**edges["ramp1_app"], "signal": "G"},
                          "ramp2_meter": {**edges["ramp2_app"], "signal": "G"}},
            "cav_states": {}, "v2v_neighbors": {},
            "vsl_states": {"vsl_1": 27.78, "vsl_2": 27.78},
            "meter_states": {"ramp1_meter": "G", "ramp2_meter": "G"},
            "network_info": build_network_info()}


def main():
    controller = CentralizedController()
    controller.network_info = build_network_info()
    controller.initialize()

    scenarios = [
        ("高峰已恶化(过晚)", peak_observation(),
         [14.0, 45.0, 38.0, 55.0, 30.0], (25.0, 38.0),
         [(920.0, 10.0), (950.0, 25.0)], [(920.0, 15.0), (950.0, 38.0)]),
        ("突破前夕(应预防)", peak_observation(t=560.0),
         [14.0, 16.0, 22.0, 17.0, 14.0], (6.0, 4.0),
         [(530.0, 1.0), (560.0, 6.0)], [(530.0, 0.0), (560.0, 4.0)]),
    ]
    for name, obs, k0, q0, h1, h2 in scenarios:
        controller.queue_history = {"ramp1_meter": list(h1),
                                    "ramp2_meter": list(h2)}
        actions = {"vsl_commands": {}, "meter_commands": {}, "cav_commands": {}}
        controller._solve_and_apply(obs, actions)
        dem = controller._estimate_demands(obs, obs["sim_time"])
        print(f"\n== 场景：{name} ==")
        print("  选择的动作:", actions or "{}（保持现状）")
        print("  需求估计: main=%.0f ramp1=%.0f ramp2=%.0f" % dem)
        prev = (27.78, 27.78, 20.0, 20.0)
        candidates = [(27.78, 27.78, 20, 20), (27.78, 27.78, 10, 10),
                      (27.78, 16.67, 20, 5), (19.44, 16.67, 5, 5),
                      (27.78, 27.78, 2, 2), (16.67, 16.67, 2, 2)]
        for v1, v2, g1, g2 in candidates:
            cost = controller._rollout(k0, q0, v1, v2, float(g1), float(g2),
                                       *dem, prev)
            print(f"  VSL=({v1:5.2f},{v2:5.2f}) green=({g1:2d},{g2:2d}) "
                  f"-> cost={cost:.4f}")


if __name__ == "__main__":
    main()
