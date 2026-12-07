import unittest
from pathlib import Path
import tempfile

from navigation_stack.profiles import load_config
from navigation_stack.report import write_reports
from navigation_stack.simulation_runner import run_matrix


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "operation_profiles.yaml"


class SimulationMatrixTests(unittest.TestCase):
    def test_profiles_and_scenarios_load(self):
        config = load_config(CONFIG)
        self.assertEqual(
            set(config.profiles),
            {
                "SNOW", "MOWING", "SWEEPING", "GROUND_DEMO", "GROUND_DEMO_BENCH_STABLE",
                "GROUND_BENCH_005", "GROUND_BENCH_008", "GROUND_BENCH_010", "GROUND_BENCH_012",
            },
        )
        self.assertEqual(len(config.scenarios), 4)
        self.assertGreater(config.simulation.max_duration_s, 0.0)

    def test_matrix_covers_first_three_templates(self):
        results = run_matrix(
            CONFIG,
            profiles=("SWEEPING",),
            templates=("STRAIGHT_RUN", "U_TURN", "N_SHIFT"),
        )
        self.assertEqual(len(results), 12)
        self.assertTrue(all(result.template for result in results))
        self.assertTrue(all(result.classification in {
            "PASS", "DEGRADED", "RETRY", "ABORT"
        } for result in results))
        self.assertTrue(all(
            result.classification != "ABORT" for result in results
        ))

    def test_report_writes_json_and_markdown(self):
        results = run_matrix(CONFIG, profiles=("SNOW",), templates=("STRAIGHT_RUN",))
        with tempfile.TemporaryDirectory() as directory:
            json_path, markdown_path = write_reports(results, directory)
            self.assertTrue(json_path.exists())
            self.assertTrue(markdown_path.exists())
            self.assertIn("STRAIGHT_RUN", json_path.read_text(encoding="utf-8"))
            self.assertIn("Navigation Simulation Summary", markdown_path.read_text(
                encoding="utf-8"
            ))


if __name__ == "__main__":
    unittest.main()
