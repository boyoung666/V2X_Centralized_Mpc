"""正式条件、配对边界、相对变化与完整种子汇总检查。"""
import json
import io
import sys
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from contextlib import redirect_stdout
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluation import compare_results, formal_cases, write_report
from run_experiments import build_cases, main


def result(controller="baseline", seed=42, accident=False):
    sample = {"controller_key": controller, "seed": seed, "cav_penetration": .4,
              "accident_enabled": accident, "demand_duration_sec": 1800., "drain_duration_sec": 900.,
              "step_length_sec": .1, "accident_requested_time": 600. if accident else None,
              "accident_duration_sec": 300. if accident else None,
              "accident_lane": "main_merge1_1" if accident else None,
              "demand_sha256": f"demand-{seed}", "scenario_sha256": "scene", "sumo_version": "SUMO 1.27.1",
              "accident_actual_time": 600. if accident else None, "algorithm_implemented": True,
              "cleared": True, "completed_vehicles": 2450, "scheduled_vehicles": 2450,
              "collision_events": 0, "teleport_events": 0, "valid_for_comparison": True,
              "tts_veh_h": 100., "total_delay_veh_s": 2000., "throughput_veh_h": 4000.,
              "speed_std_mean_mps": 8., "hard_braking_per_1000_departed": 10.,
              "latency_mean_ms": .001, "latency_p95_ms": .002, "latency_max_ms": .003}
    return sample


class EvaluationTests(unittest.TestCase):
    def test_formal_grid_is_exact_and_overrides_are_rejected(self):
        cases = formal_cases()
        self.assertEqual(len(set(cases)), 18)
        self.assertEqual({case[0] for case in cases}, {42, 43, 44})
        self.assertEqual({case[1] for case in cases}, {.2, .4, .6})
        self.assertEqual({case[2] for case in cases}, {False, True})
        args = SimpleNamespace(formal=True, seeds=[42, 43, 44], penetrations=[.2, .4, .6],
                               duration=1800., drain_duration=900., accident=False)
        self.assertEqual(build_cases(args), cases)
        for field, value in (("seeds", [42]), ("penetrations", [.4]), ("duration", 30.), ("accident", True)):
            bad = deepcopy(args)
            setattr(bad, field, value)
            with self.assertRaises(ValueError):
                build_cases(bad)

    def test_signed_improvements_and_latency_absolute_values(self):
        baseline, algorithm = result(), result("group1")
        algorithm.update(tts_veh_h=90., throughput_veh_h=4400., hard_braking_per_1000_departed=12., latency_p95_ms=20.)
        rows, aggregate = compare_results([baseline, algorithm], expected_seeds=(42,))
        row, = rows
        self.assertEqual(row["status"], "valid")
        self.assertEqual(row["tts_veh_h_improvement_pct"], 10.)
        self.assertEqual(row["throughput_veh_h_improvement_pct"], 10.)
        self.assertEqual(row["hard_braking_per_1000_departed_improvement_pct"], -20.)
        self.assertEqual(row["latency_p95_ms"], 20.)
        self.assertNotIn("latency_p95_ms_improvement_pct", row)
        self.assertTrue(aggregate[0]["complete"])

    def test_different_conditions_and_fingerprints_never_pair(self):
        for field, value in (("seed", 43), ("cav_penetration", .6), ("demand_sha256", "other"),
                             ("scenario_sha256", "other"), ("sumo_version", "other"),
                             ("demand_duration_sec", 30.), ("drain_duration_sec", 600.),
                             ("accident_enabled", True)):
            with self.subTest(field=field):
                algorithm = result("group1")
                algorithm[field] = value
                if field == "accident_enabled":
                    algorithm["accident_actual_time"] = 600.
                rows, _ = compare_results([result(), algorithm])
                self.assertEqual(rows[0]["status"], "missing_matching_baseline")
                self.assertIsNone(rows[0]["tts_veh_h_improvement_pct"])

    def test_invalid_and_duplicate_runs_are_not_averaged(self):
        for field, value, expected in (("algorithm_implemented", False, "algorithm_not_implemented"),
                                       ("cleared", False, "not_cleared"), ("collision_events", 1, "collision_or_teleport")):
            algorithm = result("group1")
            algorithm[field] = value
            rows, _ = compare_results([result(), algorithm])
            self.assertEqual(rows[0]["status"], expected)
        for data, expected in (([result(), result(), result("group1")], "duplicate_baseline_condition"),
                               ([result(), result("group1"), result("group1")], "duplicate_algorithm_condition")):
            rows, aggregate = compare_results(data)
            self.assertTrue(all(row["status"] == expected for row in rows))
            self.assertIsNone(aggregate[0]["tts_veh_h_mean"])

    def test_all_three_seeds_are_required_and_sample_variation_is_reported(self):
        data = []
        for seed, tts in ((42, 90.), (43, 95.), (44, 105.)):
            algorithm = result("group1", seed)
            algorithm["tts_veh_h"] = tts
            data.extend((result(seed=seed), algorithm))
        _, aggregate = compare_results(data[:-2])
        self.assertFalse(aggregate[0]["complete"])
        self.assertIsNone(aggregate[0]["tts_veh_h_improvement_pct_mean"])
        _, aggregate = compare_results(data)
        self.assertEqual(aggregate[0]["baseline_tts_veh_h_mean"], 100.)
        self.assertEqual(aggregate[0]["baseline_tts_veh_h_std"], 0.)
        self.assertAlmostEqual(aggregate[0]["tts_veh_h_improvement_pct_mean"], 10 / 3)
        self.assertGreater(aggregate[0]["tts_veh_h_improvement_pct_std"], 0)

    def test_zero_baseline_and_accident_time_difference_are_explicit(self):
        baseline = result()
        baseline["hard_braking_per_1000_departed"] = 0.
        rows, _ = compare_results([baseline, result("group1")])
        self.assertIsNone(rows[0]["hard_braking_per_1000_departed_improvement_pct"])
        algorithm = result("group1", accident=True)
        algorithm["accident_actual_time"] = 600.2
        rows, _ = compare_results([result(accident=True), algorithm])
        self.assertEqual(rows[0]["status"], "accident_time_mismatch")
        self.assertIsNone(rows[0]["tts_veh_h_improvement_pct"])

    def test_report_marks_missing_runs_and_does_not_create_weighted_score(self):
        with tempfile.TemporaryDirectory() as directory:
            plan = {"formal": True, "controllers": ["baseline", "group1"], "cases": [
                {"seed": 42, "cav_penetration": .4, "accident_enabled": False}]}
            status = write_report([result()], directory, (42,), plan)
            self.assertFalse(status["weighted_score"])
            self.assertEqual(len(status["missing_runs"]), 1)
            self.assertEqual(status["missing_runs"][0]["controller"], "group1")
            self.assertEqual(json.loads((Path(directory) / "report_status.json").read_text())["valid_pairs"], 0)

    def test_legacy_and_nonfinite_results_raise_clear_errors(self):
        legacy = result()
        legacy.pop("scenario_sha256")
        with self.assertRaisesRegex(ValueError, "缺少条件字段"):
            compare_results([legacy])
        invalid = result("group1")
        invalid["tts_veh_h"] = float('nan')
        with self.assertRaisesRegex(ValueError, "非有限指标"):
            compare_results([result(), invalid])

    def test_failed_algorithm_does_not_prevent_remaining_batch_runs(self):
        with tempfile.TemporaryDirectory() as directory:
            calls = []
            def simulate(controller, options):
                calls.append(controller.name)
                if controller.name == "group1":
                    raise ValueError("intentional batch failure")
                sample = result(controller.name)
                sample.update(controller=controller.name, hard_braking_events=10, output_directory=directory)
                return sample
            argv = ["run_experiments.py", "--controllers", "baseline", "group1", "group2",
                    "--seeds", "42", "--penetrations", ".4", "--duration", "15",
                    "--drain-duration", "180", "--output-dir", directory]
            controllers = {name: (lambda key=name: SimpleNamespace(name=key)) for name in ("baseline", "group1", "group2")}
            with patch("sys.argv", argv), patch("run_experiments.CONTROLLERS", controllers), \
                    patch("run_experiments.run_simulation", side_effect=simulate), redirect_stdout(io.StringIO()):
                self.assertEqual(main(), 1)
            self.assertEqual(calls, ["baseline", "group1", "group2"])
            batch, = Path(directory).glob("batch_*")
            failures = json.loads((batch / "failed_runs.json").read_text())
            self.assertEqual(failures[0]["controller"], "group1")
            status = json.loads((batch / "metric_comparison" / "report_status.json").read_text())
            self.assertEqual(status["missing_runs"][0]["controller"], "group1")
            self.assertEqual(status["valid_pairs"], 1)


if __name__ == "__main__":
    unittest.main()
