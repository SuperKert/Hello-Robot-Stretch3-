import json
import tempfile
import unittest
from argparse import Namespace
from pathlib import Path

from benchmark_bundle.run_trials import (
    SUMMARY_FIELDS,
    _commands,
    _read_result_row,
    build_trial_plan,
    make_run_id,
)


class TrialRunnerTests(unittest.TestCase):
    def test_two_algorithm_plan_is_seeded_and_counterbalanced(self):
        plan = build_trial_plan(["classical_timeout", "information_gain"], 3, 0)
        self.assertEqual(
            [(row["repetition"], row["algorithm"]) for row in plan],
            [
                (1, "classical_timeout"), (1, "information_gain"),
                (2, "information_gain"), (2, "classical_timeout"),
                (3, "classical_timeout"), (3, "information_gain"),
            ],
        )

    def test_three_algorithm_plan_randomizes_start_and_balances_positions(self):
        plan = build_trial_plan(
            ["classical_timeout", "information_gain", "clustered_bayesian"], 3, 47
        )
        orders = [
            [row["algorithm"] for row in plan[i:i + 3]]
            for i in range(0, len(plan), 3)
        ]
        self.assertEqual(orders[1], orders[0][1:] + orders[0][:1])
        self.assertEqual(orders[2], orders[0][2:] + orders[0][:2])
        self.assertEqual(set(orders[0]), {
            "classical_timeout", "information_gain", "clustered_bayesian",
        })
        self.assertEqual(
            build_trial_plan(["classical_timeout", "information_gain", "clustered_bayesian"], 3, 47),
            plan,
        )

    def test_common_parameters_and_information_radius_are_routed(self):
        args = Namespace(
            scene="layout=L-shaped;style=Farmhouse",
            scene_task="PnPCounterToCab",
            duration=120.0,
            time_source="wall",
            base_frame="base_link",
            odom_frame="odom",
            map_sample_period=1.0,
            occupied_threshold=65,
            out_dir=Path("benchmark_results"),
            scene_seed=None,
            ground_truth_mask=None,
            target_coverage_percent=None,
            exploration_period=5.0,
            navigation_timeout=60.0,
            information_radius=2.0,
        )
        classical_obs, classical_node = _commands(args, "classical_timeout", "c1")
        ig_obs, ig_node = _commands(args, "information_gain", "i1")
        bayes_obs, bayes_node = _commands(args, "clustered_bayesian", "b1")

        self.assertIn("--algorithm", classical_obs)
        classical_json = json.loads(classical_obs[classical_obs.index("--parameters-json") + 1])
        ig_json = json.loads(ig_obs[ig_obs.index("--parameters-json") + 1])
        self.assertEqual(classical_json, {
            "exploration_period_s": 5.0,
            "navigation_timeout_s": 60.0,
        })
        self.assertEqual(ig_json, {
            "exploration_period_s": 5.0,
            "navigation_timeout_s": 60.0,
            "information_radius_m": 2.0,
        })
        self.assertIn("-p", classical_node)
        self.assertNotIn("information_radius:=2.0", classical_node)
        self.assertIn("information_radius:=2.0", ig_node)
        self.assertIn("bayesian_clustered_explorer_node", bayes_node)
        self.assertIn("information_radius:=2.0", bayes_node)
        bayes_json = json.loads(bayes_obs[bayes_obs.index("--parameters-json") + 1])
        self.assertEqual(bayes_json["information_radius_m"], 2.0)

    def test_run_ids_are_unique_and_identify_trial(self):
        first = make_run_id("layout=L-shaped;style=Farmhouse", "information_gain", 2)
        second = make_run_id("layout=L-shaped;style=Farmhouse", "information_gain", 2)
        self.assertNotEqual(first, second)
        self.assertIn("information_gain_r02", first)

    def test_trial_summary_includes_sim_to_real_ratio_from_observer_result(self):
        with tempfile.TemporaryDirectory() as temporary:
            result_dir = Path(temporary) / "run-1"
            result_dir.mkdir()
            (result_dir / "results.json").write_text(json.dumps({
                "measured_time_s": 60.0,
                "measured_wall_s": 60.0,
                "sim_time_elapsed_s": 9.0,
                "sim_to_real_time_ratio": 0.15,
                "final_map": {},
                "navigation_goal_outcomes": {},
            }), encoding="utf-8")

            row = _read_result_row(
                result_dir,
                {"repetition": 1, "algorithm": "information_gain"},
                "test-scene", "completed", 0, 0, True, True,
            )

        self.assertIn("sim_to_real_time_ratio", SUMMARY_FIELDS)
        self.assertEqual(row["sim_time_elapsed_s"], 9.0)
        self.assertEqual(row["measured_wall_s"], 60.0)
        self.assertEqual(row["sim_to_real_time_ratio"], 0.15)


if __name__ == "__main__":
    unittest.main()
