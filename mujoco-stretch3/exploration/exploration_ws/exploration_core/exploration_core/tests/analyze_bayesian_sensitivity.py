from __future__ import annotations

import math

import numpy as np
import rclpy
import tf2_ros

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node


class BayesianSensitivityNode(Node):
    def __init__(self) -> None:
        super().__init__("bayesian_sensitivity")

        self.finished = False

        self.information_radius = 2.0

        self.sensor_probabilities = [
            0.80,
            0.90,
            0.95,
            0.99,
        ]

        self.range_decays = [
            0.10,
            0.20,
            0.50,
            1.00,
        ]

        self.tf_buffer = tf2_ros.Buffer()

        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self,
        )

        self.subscription = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            10,
        )

        self.get_logger().info(
            "Waiting for one /map message..."
        )

    def map_callback(
        self,
        msg: OccupancyGrid,
    ) -> None:
        if self.finished:
            return

        map_array = np.asarray(
            msg.data,
            dtype=np.int16,
        ).reshape(
            msg.info.height,
            msg.info.width,
        )

        robot_position = self.get_robot_grid_position(
            msg
        )

        if robot_position is None:
            self.get_logger().warning(
                "Robot pose is not available yet; "
                "waiting for next /map message..."
            )
            return

        self.finished = True

        frontiers = self.find_frontiers(
            map_array
        )

        robot_row, robot_col = robot_position

        print()
        print("=" * 110)
        print("BAYESIAN SENSITIVITY ANALYSIS")
        print("=" * 110)

        print(
            f"Map size: "
            f"{msg.info.width} x {msg.info.height}"
        )

        print(
            f"Resolution: "
            f"{msg.info.resolution:.3f} m/cell"
        )

        print(
            f"Information radius: "
            f"{self.information_radius:.3f} m"
        )

        print(
            f"Frontier count: "
            f"{len(frontiers)}"
        )

        print(
            f"Robot grid position: "
            f"({robot_row:.3f}, {robot_col:.3f})"
        )

        print()

        if not frontiers:
            print("No frontiers found.")
            print("=" * 110)
            return

        # Precompute geometry-dependent quantities once.
        prepared = []

        for frontier in frontiers:
            distance_cells = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            distance_m = (
                distance_cells
                * msg.info.resolution
            )

            visible_cells = self.get_visible_unknown_cells(
                map_array,
                frontier,
                msg.info.resolution,
            )

            prepared.append(
                {
                    "frontier": frontier,
                    "distance_m": distance_m,
                    "visible_cells": visible_cells,
                    "ig": self.count_unknown_cells(
                        map_array,
                        frontier,
                        msg.info.resolution,
                    ),
                }
            )

        # --------------------------------------------------------------
        # Baseline M1 and M2
        # --------------------------------------------------------------

        max_ig = max(
            prepared,
            key=lambda item: (
                item["ig"],
                -item["distance_m"],
            ),
        )

        max_ig_distance = max(
            prepared,
            key=lambda item: (
                item["ig"] / item["distance_m"]
                if item["distance_m"] > 0.0
                else math.inf,
                item["frontier"],
            ),
        )

        print("BASELINE RESULTS")
        print("-" * 110)

        print(
            f"M1 Information Gain: "
            f"{max_ig['frontier']} "
            f"(IG={max_ig['ig']})"
        )

        print(
            f"M2 IG / distance: "
            f"{max_ig_distance['frontier']} "
            f"(IG={max_ig_distance['ig']}, "
            f"distance={max_ig_distance['distance_m']:.3f} m, "
            f"score="
            f"{max_ig_distance['ig'] / max_ig_distance['distance_m']:.3f})"
        )

        print()

        # --------------------------------------------------------------
        # Sensor probability sensitivity
        # --------------------------------------------------------------

        print("SENSITIVITY TO SENSOR PROBABILITY")
        print("-" * 110)

        for p_sensor in self.sensor_probabilities:
            winner = self.select_bayesian_frontier(
                prepared,
                msg.info.resolution,
                sensor_probability=p_sensor,
                range_decay=0.20,
            )

            print(
                f"p_sensor={p_sensor:.2f} -> "
                f"frontier={winner['frontier']}, "
                f"EIG={winner['eig']:.3f}, "
                f"EIG/d={winner['score']:.3f}"
            )

        print()

        # --------------------------------------------------------------
        # Range decay sensitivity
        # --------------------------------------------------------------

        print("SENSITIVITY TO RANGE DECAY")
        print("-" * 110)

        for decay in self.range_decays:
            winner = self.select_bayesian_frontier(
                prepared,
                msg.info.resolution,
                sensor_probability=0.95,
                range_decay=decay,
            )

            print(
                f"lambda={decay:.2f} -> "
                f"frontier={winner['frontier']}, "
                f"EIG={winner['eig']:.3f}, "
                f"EIG/d={winner['score']:.3f}"
            )

        print()

        # --------------------------------------------------------------
        # Full parameter grid
        # --------------------------------------------------------------

        print("FULL BAYESIAN PARAMETER GRID")
        print("-" * 110)

        print(
            f"{'p_sensor':>10} "
            f"{'lambda':>10} "
            f"{'Frontier':>14} "
            f"{'EIG':>12} "
            f"{'EIG/d':>12}"
        )

        print("-" * 70)

        grid_results = []

        for p_sensor in self.sensor_probabilities:
            for decay in self.range_decays:
                winner = self.select_bayesian_frontier(
                    prepared,
                    msg.info.resolution,
                    sensor_probability=p_sensor,
                    range_decay=decay,
                )

                grid_results.append(
                    {
                        "p_sensor": p_sensor,
                        "lambda": decay,
                        "frontier": winner["frontier"],
                        "eig": winner["eig"],
                        "score": winner["score"],
                    }
                )

                print(
                    f"{p_sensor:>10.2f} "
                    f"{decay:>10.2f} "
                    f"{str(winner['frontier']):>14} "
                    f"{winner['eig']:>12.3f} "
                    f"{winner['score']:>12.3f}"
                )

        print()

        # --------------------------------------------------------------
        # Winner stability
        # --------------------------------------------------------------

        winner_counts: dict[
            tuple[int, int],
            int,
        ] = {}

        for item in grid_results:
            frontier = item["frontier"]

            winner_counts[frontier] = (
                winner_counts.get(frontier, 0)
                + 1
            )

        ranked_winners = sorted(
            winner_counts.items(),
            key=lambda item: (
                -item[1],
                item[0],
            ),
        )

        print("=" * 110)
        print("WINNER STABILITY")
        print("=" * 110)

        total_cases = len(grid_results)

        for frontier, count in ranked_winners:
            percentage = (
                100.0
                * count
                / total_cases
            )

            print(
                f"Frontier {frontier}: "
                f"{count}/{total_cases} cases "
                f"({percentage:.1f}%)"
            )

        print()

        most_stable_frontier = ranked_winners[0][0]
        most_stable_count = ranked_winners[0][1]

        stability = (
            100.0
            * most_stable_count
            / total_cases
        )

        print(
            f"Most stable frontier: "
            f"{most_stable_frontier}"
        )

        print(
            f"Selection stability: "
            f"{stability:.1f}%"
        )

        print("=" * 110)
        print()

    def find_frontiers(
        self,
        map_array: np.ndarray,
    ) -> list[tuple[int, int]]:
        """
        Find free cells adjacent to at least one unknown cell.
        """
        frontiers: list[tuple[int, int]] = []

        rows, cols = map_array.shape

        for row in range(1, rows - 1):
            for col in range(1, cols - 1):
                if map_array[row, col] != 0:
                    continue

                neighbors = map_array[
                    row - 1:row + 2,
                    col - 1:col + 2,
                ]

                if np.any(neighbors == -1):
                    frontiers.append((row, col))

        return frontiers

    def select_bayesian_frontier(
        self,
        prepared: list[dict],
        resolution: float,
        sensor_probability: float,
        range_decay: float,
    ) -> dict:
        best = None

        for item in prepared:
            eig = 0.0

            for cell in item["visible_cells"]:
                distance_m = (
                    cell["distance_cells"]
                    * resolution
                )

                probability_range = (
                    self.range_probability(
                        distance_m,
                        range_decay,
                    )
                )

                eig += (
                    probability_range
                    * sensor_probability
                )

            if item["distance_m"] > 0.0:
                score = (
                    eig
                    / item["distance_m"]
                )
            else:
                score = math.inf

            candidate = {
                "frontier": item["frontier"],
                "eig": eig,
                "score": score,
                "distance_m": item["distance_m"],
                "ig": item["ig"],
            }

            if (
                best is None
                or score > best["score"]
            ):
                best = candidate

        return best

    def count_unknown_cells(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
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

        unknown_count = 0

        for r in range(
            row_min,
            row_max,
        ):
            for c in range(
                col_min,
                col_max,
            ):
                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells > radius_cells:
                    continue

                if map_array[r, c] == -1:
                    unknown_count += 1

        return unknown_count

    def get_visible_unknown_cells(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> list[dict]:
        """
        Precompute unknown cells with unobstructed line of sight.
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

        cells = []

        for r in range(
            row_min,
            row_max,
        ):
            for c in range(
                col_min,
                col_max,
            ):
                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells > radius_cells:
                    continue

                if map_array[r, c] != -1:
                    continue

                if not self.has_line_of_sight(
                    map_array,
                    row,
                    col,
                    r,
                    c,
                ):
                    continue

                cells.append(
                    {
                        "row": r,
                        "col": c,
                        "distance_cells": distance_cells,
                    }
                )

        return cells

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
            abs(end_row - start_row),
            abs(end_col - start_col),
        )

        if steps == 0:
            return True

        for i in range(1, steps):
            t = i / steps

            row = int(
                round(
                    start_row
                    + t * (end_row - start_row)
                )
            )

            col = int(
                round(
                    start_col
                    + t * (end_col - start_col)
                )
            )

            if map_array[row, col] > 0:
                return False

        return True

    @staticmethod
    def range_probability(
        distance_m: float,
        decay: float,
    ) -> float:
        if distance_m <= 1.0:
            return 1.0

        if distance_m > 20.0:
            return 0.0

        return math.exp(
            -decay
            * (distance_m - 1.0)
        )

    def get_robot_grid_position(
        self,
        map_msg: OccupancyGrid,
    ) -> tuple[float, float] | None:
        try:
            transform = (
                self.tf_buffer.lookup_transform(
                    map_msg.header.frame_id,
                    "base_footprint",
                    rclpy.time.Time(),
                    timeout=Duration(seconds=2.0),
                )
            )

        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            self.get_logger().warning(
                f"Could not determine robot pose yet: {exc}"
            )
            return None

        robot_x = (
            transform.transform.translation.x
        )
        robot_y = (
            transform.transform.translation.y
        )

        origin_x = (
            map_msg.info.origin.position.x
        )
        origin_y = (
            map_msg.info.origin.position.y
        )

        resolution = map_msg.info.resolution

        robot_col = (
            robot_x - origin_x
        ) / resolution

        robot_row = (
            robot_y - origin_y
        ) / resolution

        return robot_row, robot_col


def main(args=None) -> None:
    rclpy.init(args=args)

    node = BayesianSensitivityNode()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(
                node,
                timeout_sec=0.1,
            )

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
