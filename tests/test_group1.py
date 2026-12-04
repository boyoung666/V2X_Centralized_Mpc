"""第一组的物理量一致性与实际求解耗时回归。"""
import contextlib
import io
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import Config
from controllers.group1_centralized import CentralizedController
from run_simulation import SimulationOptions, run_simulation


class Group1Tests(unittest.TestCase):
    def setUp(self):
        self.environment = patch.dict(os.environ, {}, clear=True)
        self.environment.start()
        self.addCleanup(self.environment.stop)
        net = ET.parse(Config.NET_DIR / "corridor.net.xml").getroot()
        lanes, edge_lanes = {}, {}
        for edge in net.findall("edge"):
            edge_lanes[edge.get("id")] = [lane.get("id") for lane in edge.findall("lane")]
            for lane in edge.findall("lane"):
                lanes[lane.get("id")] = {"length": float(lane.get("length")),
                                        "default_speed": float(lane.get("speed"))}
        self.controller = CentralizedController()
        self.controller.simulation_step_length = .1
        self.controller.network_info = {"lanes": lanes, "edge_lanes": edge_lanes}
        with contextlib.redirect_stdout(io.StringIO()):
            self.controller.initialize()

    def test_measured_density_recovers_vehicle_count_and_physical_length(self):
        c = self.controller
        for index, cell in enumerate(c.CELLS):
            with self.subTest(cell=cell):
                ids = c.network_info["edge_lanes"][cell]
                lane_km = sum(c.network_info["lanes"][lane]["length"] for lane in ids) / 1000
                for count in (0, 1, 37, 100):
                    observed_density = count / lane_km
                    self.assertAlmostEqual(observed_density * c.n_cell[index], count)
                self.assertAlmostEqual(c.length_km[index], lane_km / len(ids))
                # 自由流 CFL：一个预测步不能越过整个元胞。
                self.assertLessEqual(c.vfree_default[index] * c.PREDICT_DT / 3600,
                                     c.length_km[index])

    def test_one_step_prediction_conserves_vehicles(self):
        c = self.controller
        c.horizon = 1
        c.lambda_move = 0
        k = [5.0] * 5
        initial = sum(density * lane_km for density, lane_km in zip(k, c.n_cell))
        demand = (3600.0, 225.0, 100.0)
        outlet = min(c.vfree_default[-1] * k[-1] * c.lanes[-1], c.q_lane[-1] * c.lanes[-1])
        dt = c.PREDICT_DT / 3600
        cost = c._rollout(k, (0, 0), 27.78, 27.78, 20, 20,
                          *demand, (27.78, 27.78, 20, 20))
        # 内部转移应相互抵消，只剩边界流入和最下游流出。
        self.assertAlmostEqual(cost / dt, initial + dt * (sum(demand) - outlet))

    def test_solve_latency_excludes_idle_steps_and_includes_failures(self):
        c = self.controller
        observations = {"cav_states": {}, "edge_data": {}, "ramp_data": {},
                        "loop_data": {key: {} for key in Config.LOOP_GROUPS}}
        with patch.object(c, "_solve_and_apply") as solve:
            c.step_control(1, observations)
            c.step_control(10, {})
            solve.assert_not_called()
            with patch("controllers.group1_centralized.time.perf_counter", side_effect=[1., 1.002]):
                c.step_control(10, observations)
        with patch.object(c, "_solve_and_apply", side_effect=ValueError("test")):
            with patch("controllers.group1_centralized.time.perf_counter", side_effect=[2., 2.004]):
                with contextlib.redirect_stdout(io.StringIO()):
                    c.step_control(20, observations)
        diagnostics = c.get_diagnostics()
        self.assertEqual(diagnostics["solve_attempts"], 2)
        self.assertEqual(diagnostics["solve_failures"], 1)
        self.assertAlmostEqual(diagnostics["solve_latency_mean_ms"], 3.)
        self.assertAlmostEqual(diagnostics["solve_latency_p95_ms"], 3.9)
        self.assertAlmostEqual(diagnostics["solve_latency_max_ms"], 4.)


@unittest.skipUnless(os.environ.get("V2X_INTEGRATION") == "1", "设置 V2X_INTEGRATION=1 运行真实 SUMO")
class Group1IntegrationTests(unittest.TestCase):
    def test_group1_clears_and_exports_actual_solver_diagnostics(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.dict(os.environ, {"G1_MPC_HORIZON": "60"}):
                result = run_simulation(CentralizedController(), SimulationOptions(
                    duration=30, drain_duration=180, output_dir=Path(directory)))
        self.assertTrue(result["valid_for_comparison"])
        self.assertEqual(result["collision_events"], 0)
        self.assertEqual(result["teleport_events"], 0)
        self.assertEqual(len(result["controller_sha256"]), 64)
        diagnostics = result["controller_diagnostics"]
        self.assertEqual(diagnostics["solve_failures"], 0)
        self.assertGreater(diagnostics["solve_attempts"], 0)
        self.assertGreater(diagnostics["solve_latency_mean_ms"], result["latency_mean_ms"])
        self.assertLessEqual(diagnostics["solve_latency_p95_ms"], diagnostics["solve_latency_max_ms"])
        self.assertEqual(diagnostics["prediction_horizon_sec"], 300)
        self.assertEqual(diagnostics["max_action_candidates"], 225)


if __name__ == "__main__":
    unittest.main()
