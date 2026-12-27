import unittest
from benchmark_bundle.metrics import (
    coverage_fraction,
    duration_summary,
    occupancy_counts,
    path_length,
    simulation_real_time_metrics,
)


class MetricsTests(unittest.TestCase):
    def test_occupancy_counts(self):
        self.assertEqual(occupancy_counts([-1, 0, 64, 65, 100]), {
            "total_cells": 5, "unknown_cells": 1, "known_cells": 4,
            "free_cells": 2, "occupied_cells": 2,
        })

    def test_path_length(self):
        self.assertAlmostEqual(path_length([(0, 0), (3, 4), (3, 6)]), 7.0)
        self.assertEqual(path_length([]), 0.0)

    def test_coverage_known_cells_only_in_fixed_roi(self):
        # 2x2 ground-truth cells; one occupied/non-floor cell excluded.
        result = coverage_fraction(
            occupancy=[0, -1, 100, 0], width=2, height=2,
            resolution=1.0, origin_x=0.0, origin_y=0.0, origin_yaw=0.0,
            traversable_mask=[True, True, False, True], gt_width=2, gt_height=2,
            gt_resolution=1.0, gt_origin_x=0.0, gt_origin_y=0.0, gt_origin_yaw=0.0,
        )
        self.assertEqual(result["covered_traversable_cells"], 2)
        self.assertEqual(result["total_traversable_cells"], 3)
        self.assertAlmostEqual(result["coverage_fraction"], 2 / 3)

    def test_rotated_ground_truth_grid(self):
        # A single cell rotated 90 degrees must still align to the SLAM cell.
        result = coverage_fraction(
            occupancy=[0], width=1, height=1, resolution=1.0,
            origin_x=0.0, origin_y=0.0, origin_yaw=0.0,
            traversable_mask=[True], gt_width=1, gt_height=1, gt_resolution=1.0,
            gt_origin_x=1.0, gt_origin_y=0.0, gt_origin_yaw=1.5707963267948966,
        )
        self.assertEqual(result["coverage_percent"], 100.0)

    def test_empty_summary(self):
        self.assertIsNone(duration_summary([])["median_s"])
        self.assertEqual(duration_summary([1, 2, 9])["q1_s"], 1.0)

    def test_single_cycle_summary_has_undefined_quartiles(self):
        summary = duration_summary([3.5])
        self.assertEqual(summary["n"], 1)
        self.assertEqual(summary["median_s"], 3.5)
        self.assertIsNone(summary["q1_s"])
        self.assertIsNone(summary["q3_s"])

    def test_simulation_to_real_time_ratio(self):
        result = simulation_real_time_metrics(10.98, 69.73)
        self.assertAlmostEqual(result["sim_to_real_time_ratio"], 0.15746, places=4)
        self.assertEqual(result["sim_to_real_time_ratio_status"], "available")

    def test_simulation_to_real_time_ratio_reports_unavailable_clock(self):
        result = simulation_real_time_metrics(None, 60.0)
        self.assertIsNone(result["sim_to_real_time_ratio"])
        self.assertEqual(
            result["sim_to_real_time_ratio_status"], "simulation_clock_unavailable"
        )


if __name__ == "__main__":
    unittest.main()
