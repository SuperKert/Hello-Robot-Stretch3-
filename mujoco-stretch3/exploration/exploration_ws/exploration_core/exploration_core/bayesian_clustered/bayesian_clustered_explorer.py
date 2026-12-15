from __future__ import annotations

import math
import time
from collections import deque
from typing import Optional, Sequence

import numpy as np


class BayesianClusteredExplorer:
    """
    Bayesian scoring model is intentionally kept identical to
    BayesianExplorer. Only the candidate reduction stage is new.
    """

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
        candidates_per_cluster: int = 3,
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

        self.candidates_per_cluster = max(
            1,
            int(candidates_per_cluster),
        )

        self.visited_frontiers: set[
            tuple[int, int]
        ] = set()

    # ================================================================
    # FRONTIER DETECTION
    # ================================================================

    def find_frontiers(
        self,
        map_array: np.ndarray,
        robot_position: tuple[float, float],
    ) -> list[tuple[int, int]]:
        """
        M3.1 queue-based frontier detection.
        """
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
        ] = deque([start])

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
                nr = row + drow
                nc = col + dcol

                if (
                    nr < 0
                    or nr >= rows
                    or nc < 0
                    or nc >= cols
                ):
                    continue

                neighbour = (
                    nr,
                    nc,
                )

                if neighbour in visited:
                    continue

                if map_array[nr, nc] != self.FREE:
                    continue

                visited.add(neighbour)
                queue.append(neighbour)

        return frontiers

    def find_nearest_free_cell(
        self,
        map_array: np.ndarray,
        start_row: int,
        start_col: int,
    ) -> tuple[int, int] | None:
        """Find the nearest free cell around the robot."""
        rows, cols = map_array.shape

        if (
            map_array[
                start_row,
                start_col,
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
                nr = row + drow
                nc = col + dcol

                if (
                    nr < 0
                    or nr >= rows
                    or nc < 0
                    or nc >= cols
                ):
                    continue

                neighbour = (
                    nr,
                    nc,
                )

                if neighbour in visited:
                    continue

                visited.add(neighbour)

                if map_array[nr, nc] == self.FREE:
                    return neighbour

                queue.append(neighbour)

        return None

    def is_frontier_cell(
        self,
        map_array: np.ndarray,
        row: int,
        col: int,
    ) -> bool:
        """Check whether a free cell borders unknown space."""
        rows, cols = map_array.shape

        if (
            row <= 0
            or row >= rows - 1
            or col <= 0
            or col >= cols - 1
        ):
            return False

        return bool(
            np.any(
                map_array[
                    row - 1:row + 2,
                    col - 1:col + 2,
                ]
                == self.UNKNOWN
            )
        )

    # ================================================================
    # FRONTIER CLUSTERING
    # ================================================================

    def cluster_frontiers(
        self,
        frontiers: Sequence[tuple[int, int]],
    ) -> list[list[tuple[int, int]]]:
        """
        Group neighbouring frontier cells into connected clusters.
        """
        frontier_set = set(frontiers)

        visited: set[
            tuple[int, int]
        ] = set()

        clusters: list[
            list[tuple[int, int]]
        ] = []

        for start in frontiers:
            if start in visited:
                continue

            cluster: list[
                tuple[int, int]
            ] = []

            queue: deque[
                tuple[int, int]
            ] = deque([start])

            visited.add(start)

            while queue:
                current = queue.popleft()
                cluster.append(current)

                row, col = current

                for drow, dcol in (
                    self.NEIGHBOUR_OFFSETS
                ):
                    neighbour = (
                        row + drow,
                        col + dcol,
                    )

                    if neighbour not in frontier_set:
                        continue

                    if neighbour in visited:
                        continue

                    visited.add(neighbour)
                    queue.append(neighbour)

            clusters.append(cluster)

        return clusters

    # ================================================================
    # CHEAP LOCAL INFORMATION GAIN
    # ================================================================

    def estimate_local_information_gain(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
        """
        Cheap unknown-cell count used only for candidate reduction.
        This is deliberately not the Bayesian EIG calculation.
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

        count = 0

        for r in range(
            row_min,
            row_max,
        ):
            for c in range(
                col_min,
                col_max,
            ):
                if map_array[r, c] != self.UNKNOWN:
                    continue

                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells <= radius_cells:
                    count += 1

        return count

    def select_cluster_candidates(
        self,
        clusters: Sequence[
            Sequence[tuple[int, int]]
        ],
        map_array: np.ndarray,
        resolution: float,
        robot_position: tuple[float, float],
    ) -> list[tuple[int, int]]:
        """
        Reduce each frontier cluster to representative candidates.

        Candidate types:
            1. centroid-nearest
            2. robot-nearest
            3. locally highest IG

        Duplicate candidates are removed.
        """
        robot_row, robot_col = robot_position

        candidates: list[
            tuple[int, int]
        ] = []

        for cluster in clusters:
            cluster_cells = list(cluster)

            if not cluster_cells:
                continue

            # ----------------------------------------------------------
            # Candidate 1: centroid representative
            # ----------------------------------------------------------

            centroid_row = (
                sum(
                    row
                    for row, _ in cluster_cells
                )
                / len(cluster_cells)
            )

            centroid_col = (
                sum(
                    col
                    for _, col in cluster_cells
                )
                / len(cluster_cells)
            )

            centroid_candidate = min(
                cluster_cells,
                key=lambda cell: (
                    (
                        cell[0]
                        - centroid_row
                    ) ** 2
                    + (
                        cell[1]
                        - centroid_col
                    ) ** 2
                ),
            )

            # ----------------------------------------------------------
            # Candidate 2: nearest to robot
            # ----------------------------------------------------------

            closest_candidate = min(
                cluster_cells,
                key=lambda cell: math.hypot(
                    robot_row - cell[0],
                    robot_col - cell[1],
                ),
            )

            # ----------------------------------------------------------
            # Candidate 3: highest cheap local IG
            # ----------------------------------------------------------

            highest_ig_candidate = max(
                cluster_cells,
                key=lambda cell: (
                    self.estimate_local_information_gain(
                        map_array,
                        cell,
                        resolution,
                    ),
                    -math.hypot(
                        robot_row - cell[0],
                        robot_col - cell[1],
                    ),
                ),
            )

            selected = (
                centroid_candidate,
                closest_candidate,
                highest_ig_candidate,
            )

            for candidate in selected[
                : self.candidates_per_cluster
            ]:
                if candidate not in candidates:
                    candidates.append(
                        candidate
                    )

        return candidates

    # ================================================================
    # BAYESIAN INFORMATION REGION
    # ================================================================

    def information_region_cells(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> list[
        tuple[int, int, float]
    ]:
        """Return unknown cells inside the information radius."""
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

        for r in range(
            row_min,
            row_max,
        ):
            for c in range(
                col_min,
                col_max,
            ):
                if map_array[r, c] != self.UNKNOWN:
                    continue

                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells <= radius_cells:
                    cells.append(
                        (
                            r,
                            c,
                            distance_cells,
                        )
                    )

        return cells

    # ================================================================
    # VISIBILITY
    # ================================================================

    @staticmethod
    def has_line_of_sight(
        map_array: np.ndarray,
        start_row: int,
        start_col: int,
        end_row: int,
        end_col: int,
    ) -> bool:
        """Occupied cells block line-of-sight."""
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

            if map_array[row, col] > 0:
                return False

        return True

    # ================================================================
    # RANGE MODEL
    # ================================================================

    def range_probability(
        self,
        distance_m: float,
    ) -> float:
        """Distance-dependent observation probability."""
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

    # ================================================================
    # BAYESIAN EIG
    # ================================================================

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
        """Compute the full Bayesian EIG for one candidate."""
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

            expected_gain += (
                self.range_probability(
                    distance_m
                )
                * self.sensor_probability
            )

        return (
            expected_gain,
            len(cells),
            visible_unknown,
        )

    # ================================================================
    # FRONTIER SELECTION
    # ================================================================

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
        """Select candidate with maximum EIG / distance."""
        robot_row, robot_col = robot_position

        best_frontier: Optional[
            tuple[int, int]
        ] = None

        best_eig = 0.0
        best_distance_cells = math.inf
        best_score = -math.inf
        best_unknown = 0
        best_visible = 0

        for frontier in frontiers:
            if frontier in self.visited_frontiers:
                continue

            (
                eig,
                unknown_count,
                visible_count,
            ) = self.estimate_expected_information_gain(
                map_array,
                frontier,
                resolution,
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
                best_unknown = unknown_count
                best_visible = visible_count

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

    # ================================================================
    # GRID -> WORLD
    # ================================================================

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

    # ================================================================
    # EXPLORATION CYCLE
    # ================================================================

    def explore_once(
        self,
        map_message,
        robot_position: tuple[
            float,
            float,
        ],
    ) -> dict:
        """Run one M3.2 exploration cycle."""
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

        # ------------------------------------------------------------
        # Queue-based frontier search
        # ------------------------------------------------------------

        detection_start = time.perf_counter()

        frontiers = self.find_frontiers(
            map_array,
            robot_position,
        )

        frontier_detection_time = (
            time.perf_counter()
            - detection_start
        )

        if not frontiers:
            return {
                "frontiers": [],
                "frontier_clusters": 0,
                "candidate_frontiers": 0,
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
                "frontier_clustering_time":
                    0.0,
                "frontier_candidate_time":
                    0.0,
                "frontier_selection_time":
                    0.0,
                "total_time":
                    time.perf_counter()
                    - start,
                "frontier_search_type":
                    "queue_bfs_clustered",
            }

        # ------------------------------------------------------------
        # Frontier clustering
        # ------------------------------------------------------------

        clustering_start = time.perf_counter()

        clusters = self.cluster_frontiers(
            frontiers
        )

        frontier_clustering_time = (
            time.perf_counter()
            - clustering_start
        )

        # ------------------------------------------------------------
        # Candidate reduction
        # ------------------------------------------------------------

        candidate_start = time.perf_counter()

        candidates = (
            self.select_cluster_candidates(
                clusters,
                map_array,
                map_message.info.resolution,
                robot_position,
            )
        )

        frontier_candidate_time = (
            time.perf_counter()
            - candidate_start
        )

        # ------------------------------------------------------------
        # Bayesian selection
        # ------------------------------------------------------------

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
            candidates,
            map_message.info.resolution,
            robot_position,
        )

        frontier_selection_time = (
            time.perf_counter()
            - selection_start
        )

        # ------------------------------------------------------------
        # World goal
        # ------------------------------------------------------------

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
            "frontier_clusters":
                len(clusters),
            "candidate_frontiers":
                len(candidates),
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
            "frontier_clustering_time":
                frontier_clustering_time,
            "frontier_candidate_time":
                frontier_candidate_time,
            "frontier_selection_time":
                frontier_selection_time,
            "total_time":
                time.perf_counter()
                - start,
            "frontier_search_type":
                "queue_bfs_clustered",
        }
