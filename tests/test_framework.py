"""公共框架回归检查。真实 SUMO 检查：V2X_INTEGRATION=1。"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
from xml.etree import ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from base_controller import BaseController
from config import Config
from controllers import CONTROLLERS
from demand import generate_demand
from metrics import Metrics
from run_simulation import SimulationOptions, run_simulation
from sumo_runtime import ActionExecutor, ActionValidationError, find_neighbors


class FrameworkTests(unittest.TestCase):
    def test_demand_reproducibility_and_exact_counts(self):
        with tempfile.TemporaryDirectory() as directory:
            first = generate_demand(Config.ROUTE_TEMPLATE, Path(directory) / "a.xml", 1800, .4, 42)
            second = generate_demand(Config.ROUTE_TEMPLATE, Path(directory) / "b.xml", 1800, .4, 42)
            different = generate_demand(Config.ROUTE_TEMPLATE, Path(directory) / "c.xml", 1800, .4, 43)
            self.assertEqual(first["sha256"], second["sha256"])
            self.assertNotEqual(first["sha256"], different["sha256"])
            self.assertEqual(first["route_counts"], {"r_main": {"total": 1800, "cav": 720},
                                                    "r_ramp1": {"total": 375, "cav": 150},
                                                    "r_ramp2": {"total": 275, "cav": 110}})
            vehicles = ET.parse(Path(directory) / "a.xml").getroot().findall("vehicle")
            times = [float(vehicle.get("depart")) for vehicle in vehicles]
            self.assertEqual(times, sorted(times))
            self.assertEqual(len({vehicle.get("id") for vehicle in vehicles}), 2450)

    def test_penetration_endpoints(self):
        with tempfile.TemporaryDirectory() as directory:
            for penetration in (0.0, 1.0):
                result = generate_demand(Config.ROUTE_TEMPLATE, Path(directory) / "d.xml", 30, penetration, 42)
                self.assertEqual(sum(item["cav"] for item in result["route_counts"].values()),
                                 round(result["total_vehicles"] * penetration))
            with self.assertRaises(ValueError):
                generate_demand(Config.ROUTE_TEMPLATE, Path(directory) / "bad.xml", 1800, float('nan'), 42)

    def test_neighbors_include_radius_boundary_and_negative_cells(self):
        states = {"ego": {"x": -1, "y": 0}, "near": {"x": 149, "y": 0},
                  "far": {"x": 149.01, "y": 0}}
        self.assertEqual(find_neighbors(states)["ego"], ["near"])

    def test_no_example_decisions_in_student_templates(self):
        observations = {"cav_states": {"car": {"x": 0, "y": 0, "speed": 10, "lane": "main_sec1_0"}},
                        "loop_data": {"loop_bottleneck1": {"occupancy": 100}}, "v2v_neighbors": {"car": []}}
        # 第一组已实现算法，只有第三组仍是全局接口空模板。
        for name in ("group3",):
            controller = CONTROLLERS[name]()
            for step in (1, 10, 100):
                self.assertEqual(controller.step_control(step, observations),
                                 {"vsl_commands": {}, "meter_commands": {}, "cav_commands": {}})
            self.assertFalse(controller.algorithm_implemented)

        controller = CONTROLLERS["group2"]()
        self.assertEqual(controller.vehicle_step({"ego": {}}, [], {}), ({}, [], {}))
        self.assertEqual(controller.ramp_step({}, {}), ({}, {}))
        self.assertFalse(controller.algorithm_implemented)

    def test_invalid_actions_are_rejected_before_any_execution(self):
        api = MagicMock()
        collector = SimpleNamespace(vsl_lanes={"vsl_1": ("lane",)},
                                    lanes={"lane": {"default_speed": 27.78}}, edge_lanes={})
        executor = ActionExecutor(api, collector)
        for actions in ({"vsl_commands": {"vsl_1": float('nan')}},
                        {"vsl_commands": {"vsl_1": 20}, "meter_commands": {"ramp1_meter": "GG"}},
                        {"vsl_commands": {"typo": 20}}, {"cav_commands": None}):
            with self.assertRaises(ActionValidationError):
                executor.apply(actions, {})
        api.lane.setMaxSpeed.assert_not_called()
        api.trafficlight.setRedYellowGreenState.assert_not_called()

    def test_braking_is_counted_by_episode_and_entry_wait_is_included(self):
        api = MagicMock()
        api.simulation.getDepartedNumber.return_value = 0
        api.simulation.getArrivedNumber.return_value = 0
        api.simulation.getStartingTeleportNumber.return_value = 0
        api.simulation.getCollisions.return_value = ()
        metrics = Metrics({'waiting': 0.0}, 10.0, .1)
        state = {'active': {'speed': 10.0, 'acceleration': -4.0}}
        for now in (.1, .2):
            api.simulation.getTime.return_value = now
            metrics.update(api, state, 1.0)
        self.assertEqual(metrics.hard_braking, 1)
        self.assertAlmostEqual(metrics.network_tts, .2)
        self.assertAlmostEqual(metrics.entry_wait_tts, .2)
        state['active']['acceleration'] = 0.0
        api.simulation.getTime.return_value = .3
        metrics.update(api, state, 1.0)
        state['active']['acceleration'] = -4.0
        api.simulation.getTime.return_value = .4
        metrics.update(api, state, 1.0)
        self.assertEqual(metrics.hard_braking, 2)


@unittest.skipUnless(os.environ.get("V2X_INTEGRATION") == "1", "设置 V2X_INTEGRATION=1 运行真实 SUMO")
class SumoIntegrationTests(unittest.TestCase):
    def test_actuators_observations_and_cleanup(self):
        class Probe(BaseController):
            def __init__(self):
                super().__init__("Framework_Interface_Probe")
                self.vsl_seen = self.red_seen = self.speed_seen = self.lane_seen = self.release_seen = False
                self.selected = None
                self.finalized = False

            def step_control(self, step, obs):
                test.assertEqual(set(obs["loop_data"]), set(Config.LOOP_GROUPS))
                test.assertEqual(len(obs["vsl_states"]), 2)
                test.assertEqual(len(obs["meter_states"]), 2)
                test.assertEqual(len(obs["edge_data"]), 9)
                if step > 1:
                    self.vsl_seen |= (abs(obs["vsl_states"]["vsl_1"] - 22.0) < 1e-6
                                      and abs(obs["vsl_states"]["vsl_2"] - 20.0) < 1e-6)
                    self.red_seen |= obs["meter_states"]["ramp1_meter"] == "r"
                commands = {}
                if self.selected and self.selected[0] in obs["cav_states"]:
                    info = obs["cav_states"][self.selected[0]]
                    self.release_seen |= self.speed_seen and info["speed"] > 19 and info["edge"] == "main_sec1"
                    self.speed_seen |= abs(info["speed"] - 18) < .2
                    self.lane_seen |= info["edge"] == "main_sec1" and info["lane_index"] == self.selected[1]
                    if self.speed_seen:
                        commands[self.selected[0]] = {"target_speed": -1}
                if self.selected is None:
                    for vid, info in obs["cav_states"].items():
                        if info["edge"] == "main_sec1" and info["lane_index"] < 2:
                            self.selected = (vid, info["lane_index"] + 1)
                            commands[vid] = {"target_speed": 18, "target_lane": self.selected[1]}
                            break
                return {"vsl_commands": {"vsl_1": 22, "vsl_2": 20},
                        "meter_commands": {"ramp1_meter": "r" if step < 40 else "G"},
                        "cav_commands": commands}

            def finalize(self):
                self.finalized = True

        test = self
        with tempfile.TemporaryDirectory() as directory:
            probe = Probe()
            result = run_simulation(probe, SimulationOptions(duration=45, drain_duration=180, output_dir=Path(directory)))
            self.assertTrue(all((probe.vsl_seen, probe.red_seen, probe.speed_seen,
                                 probe.lane_seen, probe.release_seen, probe.finalized)))
            self.assertTrue(result["cleared"])
            self.assertEqual(result["collision_events"], 0)
            self.assertEqual(result["teleport_events"], 0)
            self.assertTrue((Path(result["output_directory"]) / "metrics.csv").is_file())

            class Broken(BaseController):
                def __init__(self):
                    super().__init__("Intentional_Error_Test")
                    self.finalized = False

                def step_control(self, step, observations):
                    raise ValueError("intentional test failure")

                def finalize(self):
                    self.finalized = True

            broken = Broken()
            with self.assertRaisesRegex(ValueError, "intentional test failure"):
                run_simulation(broken, SimulationOptions(duration=5, drain_duration=5, output_dir=Path(directory)))
            self.assertTrue(broken.finalized)
            # 同一进程内再次运行，确认异常后的连接已经清理。
            baseline = run_simulation(CONTROLLERS["baseline"](),
                                      SimulationOptions(duration=5, drain_duration=180, output_dir=Path(directory)))
            self.assertTrue(baseline["cleared"])

    def test_incident_executes_and_vehicles_recover(self):
        with tempfile.TemporaryDirectory() as directory:
            result = run_simulation(CONTROLLERS["baseline"](), SimulationOptions(
                duration=120, drain_duration=240, accident=True, accident_time=50,
                accident_duration=10, output_dir=Path(directory)))
            self.assertIsNotNone(result["accident_vehicle"])
            self.assertTrue(result["cleared"])
            self.assertEqual(result["collision_events"], 0)
            self.assertEqual(result["teleport_events"], 0)


if __name__ == "__main__":
    unittest.main()
