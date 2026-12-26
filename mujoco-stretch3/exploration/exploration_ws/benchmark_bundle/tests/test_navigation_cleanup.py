import unittest

from benchmark_bundle.navigation_cleanup import active_goal_ids, goals_are_terminal


class NavigationCleanupTests(unittest.TestCase):
    def test_selects_only_nonterminal_goal_statuses(self):
        running = (1, 2, 3)
        completed = (4, 5, 6)
        statuses = [
            ((1,), 1), ((2,), 2), ((3,), 3),
            ((4,), 4), ((5,), 5), ((6,), 6),
            ((7,), 0),
        ]
        self.assertEqual(active_goal_ids(statuses), {((1,)), ((2,)), ((3,))})

    def test_wait_requires_a_terminal_status_for_each_target(self):
        goals = {(1,), (2,)}
        self.assertFalse(goals_are_terminal(goals, [((1,), 5), ((2,), 2)]))
        self.assertTrue(goals_are_terminal(goals, [((1,), 5), ((2,), 6)]))

    def test_missing_target_status_is_not_treated_as_terminal(self):
        self.assertFalse(goals_are_terminal({(1,)}, []))
        self.assertTrue(goals_are_terminal(set(), []))


if __name__ == "__main__":
    unittest.main()
