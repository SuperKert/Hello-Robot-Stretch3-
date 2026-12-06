from __future__ import annotations

import math
import time
from typing import Optional, Sequence, Tuple

import numpy as np


class ClassicalFrontierExplorer:
    """
    Classical nearest-frontier exploration logic based on the
    previously validated physical Stretch 3 explorer.py.
    Robot pose is supplied externally by the ROS 2 node.
    """

    UNKNOWN = -1
    FREE = 0

    def __init__(self) -> None:
        self.visited_frontiers: set[Tuple[int, int]] = set()

    def find_frontiers(self, map_array: np.ndarray) -> list[Tuple[int, int]]:
        """Find free cells adjacent to at least one unknown cell."""
        frontiers: list[Tuple[int, int]] = []

        rows, cols = map_array.shape

        for r in range(1, rows - 1):
            for c in range(1, cols - 1):
                if map_array[r, c] != self.FREE:
                    continue

                neighbors = map_array[r - 1:r + 2, c - 1:c + 2]

                if np.any(neighbors == self.UNKNOWN):
                    frontiers.append((r, c))

        return frontiers

    def choose_frontier(
        self,
        frontiers: Sequence[Tuple[int, int]],
        robot_position: Tuple[float, float],
    ) -> tuple[Optional[Tuple[int, int]], float]:
        """
        Select the nearest unvisited frontier.
        robot_position is expressed in grid coordinates:
            (row, column)
        """
        robot_row, robot_col = robot_position

        min_distance = float("inf")
        chosen_frontier: Optional[Tuple[int, int]] = None

        for frontier in frontiers:
            if frontier in self.visited_frontiers:
                continue

            distance = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            if distance < min_distance:
                min_distance = distance
                chosen_frontier = frontier

        if chosen_frontier is not None:
            self.visited_frontiers.add(chosen_frontier)

        return chosen_frontier, min_distance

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
        robot_position: Tuple[float, float],
    ) -> dict:
        """
        Perform one classical exploration cycle.
        Returns timing information and the selected goal.
        """
        start = time.perf_counter()

        map_array = np.asarray(
            map_message.data,
            dtype=np.int16,
        ).reshape(
            map_message.info.height,
            map_message.info.width,
        )

        map_conversion_time = time.perf_counter() - start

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
                "distance": math.inf,
                "map_conversion_time": map_conversion_time,
                "frontier_detection_time": frontier_detection_time,
                "frontier_selection_time": 0.0,
                "total_time": time.perf_counter() - start,
            }

        selection_start = time.perf_counter()

        chosen_frontier, distance = self.choose_frontier(
            frontiers,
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

        return {
            "frontiers": frontiers,
            "selected_frontier": chosen_frontier,
            "goal": goal,
            "distance": distance,
            "map_conversion_time": map_conversion_time,
            "frontier_detection_time": frontier_detection_time,
            "frontier_selection_time": frontier_selection_time,
            "total_time": time.perf_counter() - start,
        }
