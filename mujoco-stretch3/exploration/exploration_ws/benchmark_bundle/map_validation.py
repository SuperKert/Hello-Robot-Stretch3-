"""Pure helpers for recording whether the SLAM map evolved during a run."""
from __future__ import annotations

from typing import Any


GEOMETRY_KEYS = (
    "frame", "width", "height", "resolution_m", "origin_x_m",
    "origin_y_m", "origin_yaw_rad",
)


def compare_map_snapshots(
    initial: dict[str, Any] | None,
    final: dict[str, Any] | None,
) -> dict[str, Any]:
    """Compare saved occupancy-grid summaries without claiming reset proof."""
    if initial is None or final is None:
        return {
            "same_grid_geometry": None,
            "occupancy_changed": None,
            "known_cells_delta": None,
        }
    same_grid = all(initial.get(key) == final.get(key) for key in GEOMETRY_KEYS)
    return {
        "same_grid_geometry": same_grid,
        "occupancy_changed": (
            initial.get("occupancy_sha256") != final.get("occupancy_sha256")
        ),
        "known_cells_delta": (
            int(final["known_cells"]) - int(initial["known_cells"])
            if same_grid else None
        ),
    }
