"""Verify that failed batches and missing runner outputs remain in the evaluation."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from collect_repeat_evaluation import collect  # noqa: E402


class RepeatEvaluationTest(unittest.TestCase):
    def manifest(self):
        return dict(description="evaluation fixture", seeds=[1], runs=[
            dict(seed=1, robots=1, trial="one"), dict(seed=1, robots=3, trial="three")])

    def test_pending_run_becomes_explicit_failure_when_matrix_is_finalized(self):
        with TemporaryDirectory() as directory:
            interim = collect(Path(directory), self.manifest())
            final = collect(Path(directory), self.manifest(), final=True)
        self.assertEqual([r["state"] for r in interim["runs"]], ["PENDING", "PENDING"])
        self.assertEqual([r["state"] for r in final["runs"]],
                         ["RUNNER_FAILED", "RUNNER_FAILED"])
        self.assertEqual(final["modes"]["1"]["planned"], 1)
        self.assertEqual(final["modes"]["1"]["successful"], 0)
        self.assertEqual(final["modes"]["1"]["batch_success_rate"], 0.0)
        self.assertFalse(final["modes"]["1"]["collision_metrics_complete"])
        self.assertIsNone(final["paired_mean_time_ratio"])

    def test_failed_batch_is_retained_and_cannot_create_a_speedup(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("one", "three"):
                (root / name / "ros").mkdir(parents=True)
                (root / name / "result.json").write_text("{}")
                (root / name / "ros/events.jsonl").write_text("")

            def summarize(folder):
                single = folder.name == "one"
                return dict(seed="1", robots=1 if single else 3,
                            success=not single, delivered_count=1 if single else 3,
                            batch_sim_s=350.0 if single else 250.0, batch_wall_s=400.0,
                            contacts=dict(robot_collision_events=0,
                                          static_obstacle_collision_events=0),
                            orders="shelf1:C,shelf2:A,shelf5:B", stock={"stock_shelf1": "xyz"},
                            static_scene_sha256="fixed-scene", release_scene_verified=True)

            with patch("collect_repeat_evaluation.summarize_trial", side_effect=summarize):
                result = collect(root, self.manifest(), final=True)
                restarted = self.manifest()
                restarted["runs"].append(dict(seed=1, robots=3, trial="missing_retry"))
                retry_result = collect(root, restarted, final=True)
        self.assertEqual(result["modes"]["1"]["batch_success_rate"], 0.0)
        self.assertAlmostEqual(result["modes"]["1"]["delivery_success_rate"], 1 / 3)
        self.assertEqual(result["modes"]["3"]["batch_success_rate"], 1.0)
        self.assertIsNone(result["pairs"][0]["speedup"])
        self.assertIsNone(result["paired_mean_time_ratio"])
        self.assertEqual(retry_result["modes"]["3"]["planned"], 2)
        self.assertEqual(retry_result["modes"]["3"]["batch_success_rate"], 0.5)
        self.assertEqual(retry_result["pairs"], [])


if __name__ == "__main__":
    unittest.main()
