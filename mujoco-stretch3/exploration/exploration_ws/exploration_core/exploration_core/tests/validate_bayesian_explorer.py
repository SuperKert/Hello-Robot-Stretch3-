from __future__ import annotations

import math

import numpy as np
import rclpy
import tf2_ros

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node

from exploration_core.bayesian.bayesian_explorer import (
    BayesianExplorer,
)


class BayesianExplorerValidationNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "bayesian_explorer_validation"
        )

        self.finished = False

        self.explorer = BayesianExplorer(
            information_radius=2.0,
            range_decay=0.20,
            sensor_probability=0.95,
        )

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

        robot_position = (
            self.get_robot_grid_position(msg)
        )

        if robot_position is None:
            self.get_logger().warning(
                "Robot pose is not available yet; "
                "waiting for next /map message..."
            )
            return

        self.finished = True

        frontiers = self.explorer.find_frontiers(
            map_array
        )

        robot_row, robot_col = robot_position

        print()
        print("=" * 110)
        print(
            "BAYESIAN EXPLORER SELECTION VALIDATION"
        )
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
            f"{self.explorer.information_radius:.3f} m"
        )

        print(
            f"Range decay: "
            f"{self.explorer.range_decay:.3f}"
        )

        print(
            f"Sensor probability: "
            f"{self.explorer.sensor_probability:.3f}"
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

        # --------------------------------------------------------------
        # Independent reference calculation
        # --------------------------------------------------------------

        reference: dict[
            tuple[int, int],
            dict,
        ] = {}

        for frontier in frontiers:
            eig = (
                self.reference_expected_information_gain(
                    map_array,
                    frontier,
                    msg.info.resolution,
                )
            )

            distance_cells = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            distance_m = (
                distance_cells
                * msg.info.resolution
            )

            if distance_m > 0.0:
                score = (
                    eig
                    / distance_m
                )
            else:
                score = math.inf

            unknown_cells = (
                self.reference_unknown_count(
                    map_array,
                    frontier,
                    msg.info.resolution,
                )
            )

            visible_unknown = (
                self.reference_visible_unknown_count(
                    map_array,
                    frontier,
                    msg.info.resolution,
                )
            )

            reference[frontier] = {
                "eig": eig,
                "distance_cells": distance_cells,
                "distance_m": distance_m,
                "score": score,
                "unknown": unknown_cells,
                "visible": visible_unknown,
            }

        reference_ranked = sorted(
            reference.items(),
            key=lambda item: (
                -item[1]["score"],
                item[0],
            ),
        )

        reference_best = (
            reference_ranked[0][0]
        )

        reference_best_data = reference[
            reference_best
        ]

        # --------------------------------------------------------------
        # Algorithm selection
        # --------------------------------------------------------------

        (
            algorithm_best,
            algorithm_eig,
            algorithm_distance_cells,
            algorithm_score,
            algorithm_unknown,
            algorithm_visible,
        ) = self.explorer.choose_frontier(
            map_array,
            frontiers,
            msg.info.resolution,
            robot_position,
        )

        algorithm_distance_m = (
            algorithm_distance_cells
            * msg.info.resolution
        )

        print(
            "REFERENCE BEST FRONTIER:"
        )

        print(
            f"  frontier          = "
            f"{reference_best}"
        )

        print(
            f"  unknown cells     = "
            f"{reference_best_data['unknown']}"
        )

        print(
            f"  visible unknown   = "
            f"{reference_best_data['visible']}"
        )

        print(
            f"  EIG               = "
            f"{reference_best_data['eig']:.6f}"
        )

        print(
            f"  distance          = "
            f"{reference_best_data['distance_m']:.3f} m"
        )

        print(
            f"  EIG/d             = "
            f"{reference_best_data['score']:.6f}"
        )

        print()

        print(
            "ALGORITHM SELECTED FRONTIER:"
        )

        print(
            f"  frontier          = "
            f"{algorithm_best}"
        )

        print(
            f"  unknown cells     = "
            f"{algorithm_unknown}"
        )

        print(
            f"  visible unknown   = "
            f"{algorithm_visible}"
        )

        print(
            f"  EIG               = "
            f"{algorithm_eig:.6f}"
        )

        print(
            f"  distance          = "
            f"{algorithm_distance_m:.3f} m"
        )

        print(
            f"  EIG/d             = "
            f"{algorithm_score:.6f}"
        )

        # --------------------------------------------------------------
        # Validation
        # --------------------------------------------------------------

        matches = (
            algorithm_best == reference_best
            and math.isclose(
                algorithm_eig,
                reference_best_data["eig"],
                rel_tol=1e-10,
                abs_tol=1e-10,
            )
            and math.isclose(
                algorithm_score,
                reference_best_data["score"],
                rel_tol=1e-10,
                abs_tol=1e-10,
            )
        )

        print()
        print("=" * 110)

        if matches:
            print("RESULT: PASS")
            print(
                "BayesianExplorer selected the same "
                "frontier as the independent "
                "Bayesian EIG/d reference calculation."
            )
        else:
            print("RESULT: FAIL")
            print(
                "BayesianExplorer selection does not "
                "match the independent reference."
            )

        print("=" * 110)
        print()

        # --------------------------------------------------------------
        # Top 10 candidates
        # --------------------------------------------------------------

        print(
            "Top 10 Bayesian frontier scores:"
        )

        print(
            f"{'Rank':>4} "
            f"{'Frontier':>14} "
            f"{'IG':>8} "
            f"{'Visible':>10} "
            f"{'EIG':>12} "
            f"{'Distance':>10} "
            f"{'EIG/d':>12}"
        )

        print("-" * 90)

        for rank, (frontier, data) in enumerate(
            reference_ranked[:10],
            start=1,
        ):
            marker = (
                " <-- SELECTED"
                if frontier == algorithm_best
                else ""
            )

            print(
                f"{rank:>4} "
                f"{str(frontier):>14} "
                f"{data['unknown']:>8} "
                f"{data['visible']:>10} "
                f"{data['eig']:>12.3f} "
                f"{data['distance_m']:>10.3f} "
                f"{data['score']:>12.3f}"
                f"{marker}"
            )

        print()

    def reference_expected_information_gain(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> float:
        """
        Independent reference implementation of Bayesian EIG.
        This deliberately does not call BayesianExplorer methods.
        """
        row, col = frontier

        radius_cells = max(
            1,
            int(
                math.ceil(
                    self.explorer.information_radius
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

        eig = 0.0

        for r in range(
            row_min,
            row_max,
        ):
            for c in range(
                col_min,
                col_max,
            ):
                if map_array[r, c] != -1:
                    continue

                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells > radius_cells:
                    continue

                if not self.reference_line_of_sight(
                    map_array,
                    row,
                    col,
                    r,
                    c,
                ):
                    continue

                distance_m = (
                    distance_cells
                    * resolution
                )

                if distance_m <= 1.0:
                    p_range = 1.0
                elif distance_m > 20.0:
                    p_range = 0.0
                else:
                    p_range = math.exp(
                        -self.explorer.range_decay
                        * (distance_m - 1.0)
                    )

                eig += (
                    p_range
                    * self.explorer.sensor_probability
                )

        return eig

    def reference_unknown_count(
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
                    self.explorer.information_radius
                    / resolution
                )
            ),
        )

        rows, cols = map_array.shape

        count = 0

        for r in range(
            max(0, row - radius_cells),
            min(rows, row + radius_cells + 1),
        ):
            for c in range(
                max(0, col - radius_cells),
                min(cols, col + radius_cells + 1),
            ):
                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells > radius_cells:
                    continue

                if map_array[r, c] == -1:
                    count += 1

        return count

    def reference_visible_unknown_count(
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
                    self.explorer.information_radius
                    / resolution
                )
            ),
        )

        rows, cols = map_array.shape

        count = 0

        for r in range(
            max(0, row - radius_cells),
            min(rows, row + radius_cells + 1),
        ):
            for c in range(
                max(0, col - radius_cells),
                min(cols, col + radius_cells + 1),
            ):
                distance_cells = math.hypot(
                    r - row,
                    c - col,
                )

                if distance_cells > radius_cells:
                    continue

                if map_array[r, c] != -1:
                    continue

                if self.reference_line_of_sight(
                    map_array,
                    row,
                    col,
                    r,
                    c,
                ):
                    count += 1

        return count

    @staticmethod
    def reference_line_of_sight(
        map_array: np.ndarray,
        start_row: int,
        start_col: int,
        end_row: int,
        end_col: int,
    ) -> bool:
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

    node = BayesianExplorerValidationNode()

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
