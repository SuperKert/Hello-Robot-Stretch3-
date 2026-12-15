from __future__ import annotations

import math
import time
from collections import deque
from typing import Optional, Sequence

import numpy as np


class BayesianExplorer:

    UNKNOWN = -1
    FREE = 0

    NEIGHBOUR_OFFSETS = (
        (-1, -1),
        (-1, 0),
        (-1, 1),
        (0, -1),
        (0, 1),
        (1, -1),
        (1, 0),
        (1, 1),
    )

    def __init__(
        self,
        information_radius: float = 2.0,
        range_decay: float = 0.20,
        sensor_probability: float = 0.95,
    ) -> None:
        self.information_radius = float(
            information_radius
        )

        self.range_decay = float(
            range_decay
        )

        self.sensor_probability = float(
            sensor_probability
        )

        self.visited_frontiers: set[
            tuple[int, int]
        ] = set()

    # ==================================================================
    # FRONTIER DETECTION
    # ==================================================================

    def find_frontiers(
        self,
        map_array: np.ndarray,
        robot_position: tuple[float, float] | None = None,
    ) -> list[tuple[int, int]]:
        """
        Find reachable free frontier cells.
        If robot_position is None, the original full-grid scan is used.
        This preserves compatibility with earlier validation code.
        """
        if robot_position is None:
            return self.find_frontiers_full_scan(
                map_array
            )

        rows, cols = map_array.shape

        robot_row = int(
            round(robot_position[0])
        )

        robot_col = int(
            round(robot_position[1])
        )

        robot_row = max(
            0,
            min(rows - 1, robot_row),
        )

        robot_col = max(
            0,
            min(cols - 1, robot_col),
        )

        start = self.find_nearest_free_cell(
            map_array,
            robot_row,
            robot_col,
        )

        if start is None:
            return []

        queue: deque[
            tuple[int, int]
        ] = deque()

        queue.append(start)

        visited: set[
            tuple[int, int]
        ] = {start}

        frontiers: list[
            tuple[int, int]
        ] = []

        while queue:
            row, col = queue.popleft()

            if self.is_frontier_cell(
                map_array,
                row,
                col,
            ):
                frontiers.append(
                    (row, col)
                )

            for drow, dcol in (
                self.NEIGHBOUR_OFFSETS
            ):
                neighbour_row = row + drow
                neighbour_col = col + dcol

                if (
                    neighbour_row < 0
                    or neighbour_row >= rows
                    or neighbour_col < 0
                    or neighbour_col >= cols
                ):
                    continue

                neighbour = (
                    neighbour_row,
                    neighbour_col,
                )

                if neighbour in visited:
                    continue

                if (
                    map_array[
                        neighbour_row,
                        neighbour_col
                    ]
                    != self.FREE
                ):
                    continue

                visited.add(neighbour)
                queue.append(neighbour)

        return frontiers

    def find_frontiers_full_scan(
        self,
        map_array: np.ndarray,
    ) -> list[tuple[int, int]]:
        """
        Original full-grid frontier detection.
        Kept as a reference implementation for M3.1 timing and
        correctness comparisons.
        """
        frontiers: list[
            tuple[int, int]
        ] = []

        rows, cols = map_array.shape

        for row in range(
            1,
            rows - 1,
        ):
            for col in range(
                1,
                cols - 1,
            ):
                if (
                    map_array[
                        row,
                        col
                    ]
                    != self.FREE
                ):
                    continue

                if self.is_frontier_cell(
                    map_array,
                    row,
                    col,
                ):
                    frontiers.append(
                        (row, col)
                    )

        return frontiers

    def is_frontier_cell(
        self,
        map_array: np.ndarray,
        row: int,
        col: int,
    ) -> bool:
        """
        Determine whether a free cell borders unknown space.
        """
        rows, cols = map_array.shape

        if (
            row <= 0
            or row >= rows - 1
            or col <= 0
            or col >= cols - 1
        ):
            return False

        neighbours = map_array[
            row - 1:row + 2,
            col - 1:col + 2,
        ]

        return bool(
            np.any(
                neighbours == self.UNKNOWN
            )
        )

    def find_nearest_free_cell(
        self,
        map_array: np.ndarray,
        start_row: int,
        start_col: int,
    ) -> tuple[int, int] | None:
        """
        Find the nearest free cell when the rounded robot cell is
        occupied or otherwise not free.
        """
        rows, cols = map_array.shape

        if (
            map_array[
                start_row,
                start_col
            ]
            == self.FREE
        ):
            return (
                start_row,
                start_col,
            )

        queue: deque[
            tuple[int, int]
        ] = deque()

        queue.append(
            (
                start_row,
                start_col,
            )
        )

        visited: set[
            tuple[int, int]
        ] = {
            (
                start_row,
                start_col,
            )
        }

        while queue:
            row, col = queue.popleft()

            for drow, dcol in (
                self.NEIGHBOUR_OFFSETS
            ):
                neighbour_row = (
                    row + drow
                )

                neighbour_col = (
                    col + dcol
                )

                if (
                    neighbour_row < 0
                    or neighbour_row >= rows
                    or neighbour_col < 0
                    or neighbour_col >= cols
                ):
                    continue

                neighbour = (
                    neighbour_row,
                    neighbour_col,
                )

                if neighbour in visited:
                    continue

                visited.add(neighbour)

                if (
                    map_array[
                        neighbour_row,
                        neighbour_col
                    ]
                    == self.FREE
                ):
                    return neighbour

                queue.append(neighbour)

        return None

    # ==================================================================
    # BAYESIAN INFORMATION REGION
    # ==================================================================

    def information_region_cells(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> list[
        tuple[int, int, float]
    ]:
        """
        Return unknown cells inside the local information radius.
        Each result is:
            (row, column, distance_in_cells)
        """
        row, col = frontier

        radius_cells = max(
            1,
            int(
                math.ceil(
                    self.information_radius
                    / resolution
                )
            ),
        )

        rows, cols = map_array.shape

        row_min = max(
            0,
            row - radius_cells,
        )

        row_max = min(
            rows,
            row + radius_cells + 1,
        )

        col_min = max(
            0,
            col - radius_cells,
        )

        col_max = min(
            cols,
            col + radius_cells + 1,
        )

        cells: list[
            tuple[int, int, float]
        ] = []

        for cell_row in range(
            row_min,
            row_max,
        ):
            for cell_col in range(
                col_min,
                col_max,
            ):
                if (
                    map_array[
                        cell_row,
                        cell_col
                    ]
                    != self.UNKNOWN
                ):
                    continue

                distance_cells = math.hypot(
                    cell_row - row,
                    cell_col - col,
                )

                if (
                    distance_cells
                    > radius_cells
                ):
                    continue

                cells.append(
                    (
                        cell_row,
                        cell_col,
                        distance_cells,
                    )
                )

        return cells

    # ==================================================================
    # VISIBILITY
    # ==================================================================

    @staticmethod
    def has_line_of_sight(
        map_array: np.ndarray,
        start_row: int,
        start_col: int,
        end_row: int,
        end_col: int,
    ) -> bool:
        """
        Grid-based line-of-sight test.
        Occupied cells block visibility.
        Unknown cells do not block the line.
        """
        steps = max(
            abs(
                end_row
                - start_row
            ),
            abs(
                end_col
                - start_col
            ),
        )

        if steps == 0:
            return True

        for step in range(
            1,
            steps,
        ):
            t = step / steps

            row = int(
                round(
                    start_row
                    + t
                    * (
                        end_row
                        - start_row
                    )
                )
            )

            col = int(
                round(
                    start_col
                    + t
                    * (
                        end_col
                        - start_col
                    )
                )
            )

            if map_array[
                row,
                col
            ] > 0:
                return False

        return True

    # ==================================================================
    # RANGE MODEL
    # ==================================================================

    def range_probability(
        self,
        distance_m: float,
    ) -> float:
        """
        Distance-dependent observation probability.

        P_range = 1 for d <= 1 m.
        Beyond 1 m probability decreases exponentially.
        Beyond 20 m probability is zero.
        """
        if distance_m <= 1.0:
            return 1.0

        if distance_m > 20.0:
            return 0.0

        return math.exp(
            -self.range_decay
            * (
                distance_m
                - 1.0
            )
        )

    # ==================================================================
    # EXPECTED INFORMATION GAIN
    # ==================================================================

    def estimate_expected_information_gain(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> tuple[
        float,
        int,
        int,
    ]:
        """
        Estimate expected information gain for one frontier.
        Returns:
            expected information gain,
            total unknown cells,
            visible unknown cells.
        """
        cells = (
            self.information_region_cells(
                map_array,
                frontier,
                resolution,
            )
        )

        row, col = frontier

        expected_gain = 0.0
        visible_unknown = 0

        for (
            cell_row,
            cell_col,
            distance_cells,
        ) in cells:
            if not self.has_line_of_sight(
                map_array,
                row,
                col,
                cell_row,
                cell_col,
            ):
                continue

            visible_unknown += 1

            distance_m = (
                distance_cells
                * resolution
            )

            probability_range = (
                self.range_probability(
                    distance_m
                )
            )

            expected_gain += (
                probability_range
                * self.sensor_probability
            )

        return (
            expected_gain,
            len(cells),
            visible_unknown,
        )

    # ==================================================================
    # FRONTIER SELECTION
    # ==================================================================

    def choose_frontier(
        self,
        map_array: np.ndarray,
        frontiers: Sequence[
            tuple[int, int]
        ],
        resolution: float,
        robot_position: tuple[
            float,
            float,
        ],
    ) -> tuple[
        Optional[tuple[int, int]],
        float,
        float,
        float,
        int,
        int,
    ]:
        """
        Select frontier with maximum EIG / distance.
        """
        robot_row, robot_col = (
            robot_position
        )

        best_frontier: Optional[
            tuple[int, int]
        ] = None

        best_eig = 0.0
        best_distance_cells = math.inf
        best_score = -math.inf
        best_unknown = 0
        best_visible = 0

        for frontier in frontiers:
            if (
                frontier
                in self.visited_frontiers
            ):
                continue

            (
                eig,
                unknown_count,
                visible_count,
            ) = (
                self.estimate_expected_information_gain(
                    map_array,
                    frontier,
                    resolution,
                )
            )

            distance_cells = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            distance_m = (
                distance_cells
                * resolution
            )

            if distance_m <= 0.0:
                score = math.inf
            else:
                score = (
                    eig
                    / distance_m
                )

            if score > best_score:
                best_frontier = frontier
                best_eig = eig
                best_distance_cells = (
                    distance_cells
                )
                best_score = score
                best_unknown = (
                    unknown_count
                )
                best_visible = (
                    visible_count
                )

        if best_frontier is not None:
            self.visited_frontiers.add(
                best_frontier
            )

        return (
            best_frontier,
            best_eig,
            best_distance_cells,
            best_score,
            best_unknown,
            best_visible,
        )

    # ==================================================================
    # GRID -> WORLD
    # ==================================================================

    @staticmethod
    def grid_to_world(
        row: int,
        col: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> tuple[float, float]:
        """Convert occupancy-grid cell to map coordinates."""
        goal_x = (
            origin_x
            + (col + 0.5)
            * resolution
        )

        goal_y = (
            origin_y
            + (row + 0.5)
            * resolution
        )

        return (
            goal_x,
            goal_y,
        )

    # ==================================================================
    # EXPLORATION CYCLE
    # ==================================================================

    def explore_once(
        self,
        map_message,
        robot_position: tuple[
            float,
            float,
        ],
    ) -> dict:
        """
        Perform one Bayesian exploration cycle.

        M3.1 uses queue-based reachable frontier search.
        """
        start = time.perf_counter()

        map_array = np.asarray(
            map_message.data,
            dtype=np.int16,
        ).reshape(
            map_message.info.height,
            map_message.info.width,
        )

        map_conversion_time = (
            time.perf_counter()
            - start
        )

        # --------------------------------------------------------------
        # M3.1 queue-based frontier detection
        # --------------------------------------------------------------

        detection_start = time.perf_counter()

        frontiers = self.find_frontiers(
            map_array,
            robot_position,
        )

        frontier_detection_time = (
            time.perf_counter()
            - detection_start
        )

        # --------------------------------------------------------------
        # No frontiers
        # --------------------------------------------------------------

        if not frontiers:
            return {
                "frontiers": [],
                "selected_frontier": None,
                "goal": None,
                "expected_information_gain": 0.0,
                "distance_cells": math.inf,
                "distance_m": math.inf,
                "score": -math.inf,
                "unknown_cells": 0,
                "visible_unknown_cells": 0,
                "map_conversion_time":
                    map_conversion_time,
                "frontier_detection_time":
                    frontier_detection_time,
                "frontier_selection_time":
                    0.0,
                "total_time":
                    time.perf_counter()
                    - start,
                "frontier_search_type":
                    "queue_bfs",
            }

        # --------------------------------------------------------------
        # Bayesian frontier selection
        # --------------------------------------------------------------

        selection_start = time.perf_counter()

        (
            chosen_frontier,
            eig,
            distance_cells,
            score,
            unknown_cells,
            visible_unknown_cells,
        ) = self.choose_frontier(
            map_array,
            frontiers,
            map_message.info.resolution,
            robot_position,
        )

        frontier_selection_time = (
            time.perf_counter()
            - selection_start
        )

        # --------------------------------------------------------------
        # Convert selected frontier to world coordinates
        # --------------------------------------------------------------

        goal = None

        if chosen_frontier is not None:
            row, col = chosen_frontier

            goal = self.grid_to_world(
                row=row,
                col=col,
                resolution=(
                    map_message.info.resolution
                ),
                origin_x=(
                    map_message.info.origin
                    .position.x
                ),
                origin_y=(
                    map_message.info.origin
                    .position.y
                ),
            )

        distance_m = (
            distance_cells
            * map_message.info.resolution
            if math.isfinite(
                distance_cells
            )
            else math.inf
        )

        return {
            "frontiers": frontiers,
            "selected_frontier":
                chosen_frontier,
            "goal":
                goal,
            "expected_information_gain":
                eig,
            "distance_cells":
                distance_cells,
            "distance_m":
                distance_m,
            "score":
                score,
            "unknown_cells":
                unknown_cells,
            "visible_unknown_cells":
                visible_unknown_cells,
            "map_conversion_time":
                map_conversion_time,
            "frontier_detection_time":
                frontier_detection_time,
            "frontier_selection_time":
                frontier_selection_time,
            "total_time":
                time.perf_counter()
                - start,
            "frontier_search_type":
                "queue_bfs",
        }
