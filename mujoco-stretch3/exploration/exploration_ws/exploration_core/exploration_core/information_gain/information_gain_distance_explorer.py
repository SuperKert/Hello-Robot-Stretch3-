from __future__ import annotations

import math
import time
from typing import Optional, Sequence

import numpy as np


class InformationGainDistanceExplorer:
    """
    Frontier exploration using information gain normalized by
    distance from the robot.
    Score:
        score = information_gain / distance
    """

    UNKNOWN = -1
    FREE = 0

    def __init__(self, information_radius: float = 2.0) -> None:
        self.information_radius = float(information_radius)
        self.visited_frontiers: set[tuple[int, int]] = set()

    def find_frontiers(
        self,
        map_array: np.ndarray,
    ) -> list[tuple[int, int]]:
        """Find free cells adjacent to at least one unknown cell."""
        frontiers: list[tuple[int, int]] = []

        rows, cols = map_array.shape

        for row in range(1, rows - 1):
            for col in range(1, cols - 1):
                if map_array[row, col] != self.FREE:
                    continue

                neighbors = map_array[
                    row - 1:row + 2,
                    col - 1:col + 2,
                ]

                if np.any(neighbors == self.UNKNOWN):
                    frontiers.append((row, col))

        return frontiers

    def estimate_information_gain(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
        """Count unknown cells inside the local information region."""
        row, col = frontier

        radius_cells = max(
            1,
            int(math.ceil(
                self.information_radius / resolution
            )),
        )

        rows, cols = map_array.shape

        row_min = max(0, row - radius_cells)
        row_max = min(rows, row + radius_cells + 1)

        col_min = max(0, col - radius_cells)
        col_max = min(cols, col + radius_cells + 1)

        region = map_array[
            row_min:row_max,
            col_min:col_max,
        ]

        yy, xx = np.ogrid[
            row_min:row_max,
            col_min:col_max,
        ]

        distance_sq = (
            (yy - row) ** 2
            + (xx - col) ** 2
        )

        circular_region = (
            distance_sq <= radius_cells ** 2
        )

        return int(
            np.count_nonzero(
                (region == self.UNKNOWN)
                & circular_region
            )
        )

    def choose_frontier(
        self,
        map_array: np.ndarray,
        frontiers: Sequence[tuple[int, int]],
        resolution: float,
        robot_position: tuple[float, float],
    ) -> tuple[
        Optional[tuple[int, int]],
        float,
        float,
        float,
    ]:
        """
        Select the frontier with the highest
        information-gain-per-distance score.

        Returns:
            frontier,
            information gain,
            distance in grid cells,
            score.
        """
        robot_row, robot_col = robot_position

        best_frontier: Optional[tuple[int, int]] = None
        best_gain = 0.0
        best_distance = math.inf
        best_score = -math.inf

        for frontier in frontiers:
            if frontier in self.visited_frontiers:
                continue

            gain = float(
                self.estimate_information_gain(
                    map_array,
                    frontier,
                    resolution,
                )
            )

            distance_cells = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            if distance_cells <= 0.0:
                score = math.inf
            else:
                score = gain / distance_cells

            if score > best_score:
                best_frontier = frontier
                best_gain = gain
                best_distance = distance_cells
                best_score = score

        if best_frontier is not None:
            self.visited_frontiers.add(best_frontier)

        return (
            best_frontier,
            best_gain,
            best_distance,
            best_score,
        )

    @staticmethod
    def grid_to_world(
        row: int,
        col: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> tuple[float, float]:
        """Convert occupancy-grid cell coordinates to map coordinates."""
        goal_x = origin_x + (col + 0.5) * resolution
        goal_y = origin_y + (row + 0.5) * resolution

        return goal_x, goal_y

    def explore_once(
        self,
        map_message,
        robot_position: tuple[float, float],
    ) -> dict:
        """Perform one information-gain-per-distance cycle."""
        start = time.perf_counter()

        map_array = np.asarray(
            map_message.data,
            dtype=np.int16,
        ).reshape(
            map_message.info.height,
            map_message.info.width,
        )

        map_conversion_time = (
            time.perf_counter() - start
        )

        detection_start = time.perf_counter()

        frontiers = self.find_frontiers(map_array)

        frontier_detection_time = (
            time.perf_counter() - detection_start
        )

        if not frontiers:
            return {
                "frontiers": [],
                "selected_frontier": None,
                "goal": None,
                "information_gain": 0.0,
                "distance_cells": math.inf,
                "distance_m": math.inf,
                "score": -math.inf,
                "map_conversion_time": map_conversion_time,
                "frontier_detection_time":
                    frontier_detection_time,
                "frontier_selection_time": 0.0,
                "total_time":
                    time.perf_counter() - start,
            }

        selection_start = time.perf_counter()

        (
            chosen_frontier,
            information_gain,
            distance_cells,
            score,
        ) = self.choose_frontier(
            map_array,
            frontiers,
            map_message.info.resolution,
            robot_position,
        )

        frontier_selection_time = (
            time.perf_counter() - selection_start
        )

        goal = None

        if chosen_frontier is not None:
            row, col = chosen_frontier

            goal = self.grid_to_world(
                row=row,
                col=col,
                resolution=map_message.info.resolution,
                origin_x=map_message.info.origin.position.x,
                origin_y=map_message.info.origin.position.y,
            )

        distance_m = (
            distance_cells * map_message.info.resolution
            if math.isfinite(distance_cells)
            else math.inf
        )

        return {
            "frontiers": frontiers,
            "selected_frontier": chosen_frontier,
            "goal": goal,
            "information_gain": information_gain,
            "distance_cells": distance_cells,
            "distance_m": distance_m,
            "score": score,
            "map_conversion_time": map_conversion_time,
            "frontier_detection_time":
                frontier_detection_time,
            "frontier_selection_time":
                frontier_selection_time,
            "total_time":
                time.perf_counter() - start,
        }
