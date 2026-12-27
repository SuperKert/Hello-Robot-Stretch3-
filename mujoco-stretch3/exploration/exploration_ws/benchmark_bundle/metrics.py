"""Pure-Python helpers for repeatable Stretch 3 exploration experiments."""
from __future__ import annotations

import math
from statistics import median
from typing import Iterable, Sequence


def occupancy_counts(data: Sequence[int], occupied_threshold: int = 65) -> dict[str, int]:
    """Count known/free/occupied cells in a ROS OccupancyGrid data array.

    ROS convention: -1 is unknown, 0..100 is observed occupancy probability.
    Values 0..64 are classed free and 65..100 occupied; keep the threshold
    configurable in the caller if the map's occupancy convention differs.
    """
    unknown = sum(1 for value in data if int(value) < 0)
    occupied = sum(1 for value in data if int(value) >= occupied_threshold)
    total = len(data)
    return {
        "total_cells": total,
        "unknown_cells": unknown,
        "known_cells": total - unknown,
        "free_cells": total - unknown - occupied,
        "occupied_cells": occupied,
    }


def path_length(points: Iterable[Sequence[float]]) -> float:
    """Sum planar Euclidean distances between sequential (x, y) samples."""
    pts = iter(points)
    try:
        previous = next(pts)
    except StopIteration:
        return 0.0
    total = 0.0
    for current in pts:
        total += math.hypot(float(current[0]) - float(previous[0]),
                            float(current[1]) - float(previous[1]))
        previous = current
    return total


def _world_to_grid(x: float, y: float, resolution: float,
                   origin_x: float, origin_y: float, origin_yaw: float) -> tuple[int, int]:
    dx, dy = x - origin_x, y - origin_y
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    return math.floor(local_x / resolution), math.floor(local_y / resolution)


def coverage_fraction(
    occupancy: Sequence[int], width: int, height: int,
    resolution: float, origin_x: float, origin_y: float, origin_yaw: float,
    traversable_mask: Sequence[bool], gt_width: int, gt_height: int,
    gt_resolution: float, gt_origin_x: float, gt_origin_y: float,
    gt_origin_yaw: float,
) -> dict[str, float | int]:
    """Coverage of fixed ground-truth traversable cells observed by SLAM.

    The mask is row-major, x varies fastest, and True marks traversable floor.
    A ground-truth cell is covered when the SLAM cell containing its center is
    known (occupancy != -1). Coordinates and origins use metres and radians.
    """
    if resolution <= 0 or gt_resolution <= 0:
        raise ValueError("Map resolutions must be positive")
    if len(occupancy) != width * height:
        raise ValueError("SLAM occupancy length does not match width * height")
    if len(traversable_mask) != gt_width * gt_height:
        raise ValueError("Ground-truth mask length does not match width * height")

    denominator = sum(bool(v) for v in traversable_mask)
    if denominator == 0:
        raise ValueError("Ground-truth traversable mask is empty")

    covered = 0
    for gy in range(gt_height):
        for gx in range(gt_width):
            if not traversable_mask[gy * gt_width + gx]:
                continue
            world_x = gt_origin_x + (gx + 0.5) * gt_resolution * math.cos(gt_origin_yaw) - (gy + 0.5) * gt_resolution * math.sin(gt_origin_yaw)
            world_y = gt_origin_y + (gx + 0.5) * gt_resolution * math.sin(gt_origin_yaw) + (gy + 0.5) * gt_resolution * math.cos(gt_origin_yaw)
            sx, sy = _world_to_grid(world_x, world_y, resolution, origin_x, origin_y, origin_yaw)
            if 0 <= sx < width and 0 <= sy < height:
                value = int(occupancy[sy * width + sx])
                if value >= 0:
                    covered += 1
    return {
        "covered_traversable_cells": covered,
        "total_traversable_cells": denominator,
        "coverage_fraction": covered / denominator,
        "coverage_percent": 100.0 * covered / denominator,
    }


def duration_summary(values: Sequence[float]) -> dict[str, float | int | None]:
    """Summarize algorithm-cycle durations without assuming normality."""
    if not values:
        return {"n": 0, "median_s": None, "mean_s": None, "min_s": None, "max_s": None}
    ordered = sorted(float(v) for v in values)
    n = len(ordered)
    if n % 2:
        lower_half = ordered[:n // 2]
        upper_half = ordered[n // 2 + 1:]
    else:
        lower_half = ordered[:n // 2]
        upper_half = ordered[n // 2:]
    q1 = median(lower_half) if lower_half else None
    q3 = median(upper_half) if upper_half else None
    return {
        "n": n,
        "median_s": median(ordered),
        "mean_s": sum(ordered) / n,
        "q1_s": q1,
        "q3_s": q3,
        "min_s": ordered[0],
        "max_s": ordered[-1],
    }


def simulation_real_time_metrics(
    sim_elapsed_s: float | None, wall_elapsed_s: float | None,
) -> dict[str, float | str | None]:
    """Return a simulation-to-wall-time ratio and an explicit availability status."""
    if sim_elapsed_s is None or sim_elapsed_s < 0:
        return {"sim_to_real_time_ratio": None,
                "sim_to_real_time_ratio_status": "simulation_clock_unavailable"}
    if wall_elapsed_s is None or wall_elapsed_s <= 0:
        return {"sim_to_real_time_ratio": None,
                "sim_to_real_time_ratio_status": "wall_elapsed_unavailable"}
    if sim_elapsed_s == 0:
        return {"sim_to_real_time_ratio": None,
                "sim_to_real_time_ratio_status": "simulation_clock_did_not_advance"}
    return {"sim_to_real_time_ratio": sim_elapsed_s / wall_elapsed_s,
            "sim_to_real_time_ratio_status": "available"}
