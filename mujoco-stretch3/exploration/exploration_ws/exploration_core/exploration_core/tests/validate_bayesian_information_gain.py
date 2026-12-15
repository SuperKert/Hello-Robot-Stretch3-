from __future__ import annotations

import math

import numpy as np
import rclpy
import tf2_ros

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node


class BayesianInformationGainValidationNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "bayesian_information_gain_validation"
        )

        self.received = False
        self.finished = False

        # Bayesian model parameters.
        self.information_radius = 2.0
        self.sensor_probability = 0.95
        self.range_decay = 0.20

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
        if self.received or self.finished:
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

        self.received = True

        frontiers = self.find_frontiers(
            map_array
        )

        print()
        print("=" * 110)
        print(
            "BAYESIAN INFORMATION GAIN MODEL VALIDATION"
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
            f"{self.information_radius:.3f} m"
        )

        print(
            f"Sensor probability: "
            f"{self.sensor_probability:.3f}"
        )

        print(
            f"Range decay lambda: "
            f"{self.range_decay:.3f}"
        )

        print(
            f"Frontier count: "
            f"{len(frontiers)}"
        )

        robot_row, robot_col = robot_position

        print(
            f"Robot grid position: "
            f"({robot_row:.3f}, {robot_col:.3f})"
        )

        print()

        if not frontiers:
            print("No frontiers found.")
            print("=" * 110)

            self.finished = True
            return

        # ------------------------------------------------------------------
        # Calculate Bayesian quantities for all frontiers.
        # ------------------------------------------------------------------

        results = []

        for frontier in frontiers:
            ig = self.count_unknown_cells(
                map_array,
                frontier,
                msg.info.resolution,
            )

            distance_cells = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            distance_m = (
                distance_cells
                * msg.info.resolution
            )

            visible_unknown = (
                self.count_visible_unknown_cells(
                    map_array,
                    frontier,
                    msg.info.resolution,
                )
            )

            eig = self.calculate_expected_information_gain(
                map_array,
                frontier,
                msg.info.resolution,
            )

            if distance_m > 0.0:
                eig_distance = (
                    eig / distance_m
                )
            else:
                eig_distance = math.inf

            results.append(
                {
                    "frontier": frontier,
                    "ig": ig,
                    "distance_m": distance_m,
                    "visible_unknown": visible_unknown,
                    "eig": eig,
                    "eig_distance": eig_distance,
                }
            )

        # ------------------------------------------------------------------
        # Sort by expected information gain per metre.
        # ------------------------------------------------------------------

        ranked = sorted(
            results,
            key=lambda item: (
                -item["eig_distance"],
                item["frontier"],
            ),
        )

        best = ranked[0]

        print(
            f"{'Rank':>4} "
            f"{'Frontier':>14} "
            f"{'IG':>8} "
            f"{'Distance':>10} "
            f"{'Visible':>10} "
            f"{'EIG':>12} "
            f"{'EIG/d':>12}"
        )

        print("-" * 90)

        for rank, item in enumerate(
            ranked[:10],
            start=1,
        ):
            marker = (
                " <-- BEST"
                if item["frontier"] == best["frontier"]
                else ""
            )

            print(
                f"{rank:>4} "
                f"{str(item['frontier']):>14} "
                f"{item['ig']:>8} "
                f"{item['distance_m']:>10.3f} "
                f"{item['visible_unknown']:>10} "
                f"{item['eig']:>12.3f} "
                f"{item['eig_distance']:>12.3f}"
                f"{marker}"
            )

        print()
        print("=" * 110)

        print(
            "Selected Bayesian frontier:"
        )

        print(
            f"  frontier          = "
            f"{best['frontier']}"
        )

        print(
            f"  information gain  = "
            f"{best['ig']} cells"
        )

        print(
            f"  distance          = "
            f"{best['distance_m']:.3f} m"
        )

        print(
            f"  visible unknown   = "
            f"{best['visible_unknown']} cells"
        )

        print(
            f"  expected IG       = "
            f"{best['eig']:.3f}"
        )

        print(
            f"  expected IG/d     = "
            f"{best['eig_distance']:.3f}"
        )

        print("=" * 110)
        print()

        self.finished = True

    @staticmethod
    def find_frontiers(
        map_array: np.ndarray,
    ) -> list[tuple[int, int]]:
        """Find free cells adjacent to at least one unknown cell."""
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

    def count_unknown_cells(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
        """Count unknown cells inside the information radius."""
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

    def count_visible_unknown_cells(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
        """
        Count unknown cells that have an unobstructed line of sight
        from the frontier.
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

        visible_unknown = 0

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

                if self.has_line_of_sight(
                    map_array,
                    row,
                    col,
                    r,
                    c,
                ):
                    visible_unknown += 1

        return visible_unknown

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

    def calculate_expected_information_gain(
        self,
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> float:
        """
        Calculate the first simplified Bayesian EIG estimate.

        Each unknown cell has one bit of prior uncertainty.
        The expected contribution is weighted by:
            range probability
            visibility
            sensor observation probability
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

        expected_gain = 0.0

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

                if not self.has_line_of_sight(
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

                range_probability = (
                    self.range_probability(
                        distance_m
                    )
                )

                expected_gain += (
                    range_probability
                    * self.sensor_probability
                )

        return expected_gain

    def range_probability(
        self,
        distance_m: float,
    ) -> float:
        """Calculate the distance-dependent observation probability."""
        if distance_m <= 1.0:
            return 1.0

        if distance_m > 20.0:
            return 0.0

        return math.exp(
            -self.range_decay
            * (distance_m - 1.0)
        )

    def get_robot_grid_position(
        self,
        map_msg: OccupancyGrid,
    ) -> tuple[float, float] | None:
        """Get robot position in occupancy-grid coordinates."""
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

    node = BayesianInformationGainValidationNode()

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
