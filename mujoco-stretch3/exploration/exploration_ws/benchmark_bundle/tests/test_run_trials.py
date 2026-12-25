import unittest
from unittest.mock import patch

from benchmark_bundle.run_trials import build_trial_plan


class TrialRunnerTests(unittest.TestCase):
    def test_randomizes_starting_order_and_rotates_repetitions(self):
        algorithms = [
            "classical_timeout",
            "information_gain",
            "clustered_bayesian",
        ]

        with patch(
            "benchmark_bundle.run_trials.random.shuffle",
            side_effect=lambda items: items.reverse(),
        ) as shuffle:
            plan = build_trial_plan(algorithms, repetitions=3)

        shuffle.assert_called_once()
        expected_orders = [
            ["clustered_bayesian", "information_gain", "classical_timeout"],
            ["information_gain", "classical_timeout", "clustered_bayesian"],
            ["classical_timeout", "clustered_bayesian", "information_gain"],
        ]
        for repetition, expected in enumerate(expected_orders, start=1):
            actual = [
                trial["algorithm"]
                for trial in plan
                if trial["repetition"] == repetition
            ]
            self.assertEqual(actual, expected)

    def test_each_repetition_contains_every_algorithm(self):
        algorithms = [
            "classical_timeout",
            "information_gain",
            "clustered_bayesian",
        ]
        with patch(
            "benchmark_bundle.run_trials.random.shuffle",
            side_effect=lambda items: None,
        ):
            plan = build_trial_plan(algorithms, repetitions=3)

        self.assertEqual(len(plan), 9)
        for repetition in range(1, 4):
            actual = {
                trial["algorithm"]
                for trial in plan
                if trial["repetition"] == repetition
            }
            self.assertEqual(actual, set(algorithms))


if __name__ == "__main__":
    unittest.main()
