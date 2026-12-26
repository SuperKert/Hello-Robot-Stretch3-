import unittest

from benchmark_bundle.map_validation import compare_map_snapshots


def snapshot(known_cells, digest, width=2):
    return {
        "frame": "map",
        "width": width,
        "height": 2,
        "resolution_m": 0.05,
        "origin_x_m": 0.0,
        "origin_y_m": 0.0,
        "origin_yaw_rad": 0.0,
        "known_cells": known_cells,
        "occupancy_sha256": digest,
    }


class MapValidationTests(unittest.TestCase):
    def test_detects_map_change_on_same_grid(self):
        result = compare_map_snapshots(snapshot(2, "before"), snapshot(4, "after"))
        self.assertTrue(result["same_grid_geometry"])
        self.assertTrue(result["occupancy_changed"])
        self.assertEqual(result["known_cells_delta"], 2)

    def test_does_not_compare_known_cell_delta_across_grid_changes(self):
        result = compare_map_snapshots(
            snapshot(2, "before"), snapshot(4, "after", width=3)
        )
        self.assertFalse(result["same_grid_geometry"])
        self.assertTrue(result["occupancy_changed"])
        self.assertIsNone(result["known_cells_delta"])

    def test_missing_map_is_reported_as_unavailable(self):
        result = compare_map_snapshots(None, snapshot(4, "after"))
        self.assertIsNone(result["same_grid_geometry"])
        self.assertIsNone(result["occupancy_changed"])
        self.assertIsNone(result["known_cells_delta"])


if __name__ == "__main__":
    unittest.main()
