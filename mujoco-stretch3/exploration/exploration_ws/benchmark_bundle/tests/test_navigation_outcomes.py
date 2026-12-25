import unittest
from types import SimpleNamespace

from benchmark_bundle.navigation_outcomes import RunGoalOutcomes


def make_status(goal_id: str, code: int):
    return SimpleNamespace(
        status=code,
        goal_info=SimpleNamespace(
            goal_id=SimpleNamespace(uuid=goal_id.encode("ascii")),
        ),
    )


class RunGoalOutcomesTests(unittest.TestCase):
    def test_ignores_stale_terminal_goal_from_previous_trial(self):
        tracker = RunGoalOutcomes()
        tracker.observe([make_status("old-goal", 4)])
        self.assertEqual(tracker.counts["succeeded"], 0)

    def test_counts_goal_seen_active_during_this_run(self):
        tracker = RunGoalOutcomes()
        tracker.observe([make_status("current-goal", 2)])
        tracker.observe([make_status("current-goal", 4)])
        self.assertEqual(tracker.counts["succeeded"], 1)

    def test_repeated_terminal_status_counts_only_once(self):
        tracker = RunGoalOutcomes()
        tracker.observe([make_status("current-goal", 1)])
        tracker.observe([make_status("current-goal", 5)])
        tracker.observe([make_status("current-goal", 5)])
        self.assertEqual(tracker.counts["canceled"], 1)

    def test_aborted_and_canceled_are_counted_separately(self):
        tracker = RunGoalOutcomes()
        tracker.observe([
            make_status("aborted-goal", 2),
            make_status("canceled-goal", 3),
        ])
        tracker.observe([
            make_status("aborted-goal", 6),
            make_status("canceled-goal", 5),
        ])
        self.assertEqual(tracker.counts["aborted"], 1)
        self.assertEqual(tracker.counts["canceled"], 1)


if __name__ == "__main__":
    unittest.main()
