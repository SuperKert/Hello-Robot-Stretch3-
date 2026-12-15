from __future__ import annotations

import math

import numpy as np
import rclpy
import tf2_ros

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node

from exploration_core.information_gain.information_gain_distance_explorer import (
    InformationGainDistanceExplorer,
)


class InformationGainDistanceValidationNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "information_gain_distance_validation"
        )

        self.received = False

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

        self.explorer = InformationGainDistanceExplorer(
            information_radius=2.0
        )

        self.get_logger().info(
            "Waiting for one /map message..."
        )

    def map_callback(
        self,
        msg: OccupancyGrid,
    ) -> None:
        if self.received:
            return

        map_array = np.asarray(
            msg.data,
            dtype=np.int16,
        ).reshape(
            msg.info.height,
            msg.info.width,
        )

        resolution = msg.info.resolution

        robot_position = self.get_robot_grid_position(
            msg
        )

        if robot_position is None:
            self.get_logger().warning(
                "Robot pose is not available yet; "
                "waiting for the next /map message..."
            )
            return

        self.received = True

        frontiers = self.explorer.find_frontiers(
            map_array
        )

        print()
        print("=" * 90)
        print(
            "INFORMATION GAIN / DISTANCE "
            "SELECTION VALIDATION"
        )
        print("=" * 90)

        print(
            f"Map size: "
            f"{msg.info.width} x {msg.info.height}"
        )

        print(
            f"Resolution: "
            f"{resolution:.3f} m/cell"
        )

        print(
            f"Information radius: "
            f"{self.explorer.information_radius:.3f} m"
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
            print("=" * 90)
            self.shutdown()
            return

        # ------------------------------------------------------------------
        # Independent reference calculation
        # ------------------------------------------------------------------

        reference_scores: dict[
            tuple[int, int],
            float,
        ] = {}

        reference_details: dict[
            tuple[int, int],
            tuple[int, float, float],
        ] = {}

        for frontier in frontiers:
            gain = self.manual_information_gain(
                map_array,
                frontier,
                resolution,
            )

            distance_cells = math.hypot(
                robot_row - frontier[0],
                robot_col - frontier[1],
            )

            distance_m = (
                distance_cells * resolution
            )

            if distance_cells <= 0.0:
                score = math.inf
            else:
                score = gain / distance_cells

            reference_scores[frontier] = score

            reference_details[frontier] = (
                gain,
                distance_cells,
                distance_m,
            )

        max_score = max(
            reference_scores.values()
        )

        reference_best = [
            frontier
            for frontier, score
            in reference_scores.items()
            if math.isclose(
                score,
                max_score,
                rel_tol=1e-12,
                abs_tol=1e-12,
            )
        ]

        # ------------------------------------------------------------------
        # Algorithm selection
        # ------------------------------------------------------------------

        (
            algorithm_best,
            algorithm_gain,
            algorithm_distance_cells,
            algorithm_score,
        ) = self.explorer.choose_frontier(
            map_array,
            frontiers,
            resolution,
            robot_position,
        )

        algorithm_distance_m = (
            algorithm_distance_cells
            * resolution
        )

        print(
            f"Reference maximum score: "
            f"{max_score:.6f} cells/m"
        )

        print(
            "Reference best frontier(s):"
        )

        for frontier in reference_best:
            gain, distance_cells, distance_m = (
                reference_details[frontier]
            )

            print(
                f"  {frontier} -> "
                f"IG={gain} cells, "
                f"distance={distance_m:.3f} m, "
                f"score={gain / distance_cells:.6f} cells/m"
            )

        print()

        print(
            "Algorithm selected frontier:"
        )

        print(
            f"  {algorithm_best} -> "
            f"IG={algorithm_gain:.0f} cells, "
            f"distance={algorithm_distance_m:.3f} m, "
            f"score={algorithm_score:.6f} cells/m"
        )

        print()

        # ------------------------------------------------------------------
        # Validation result
        # ------------------------------------------------------------------

        score_matches = (
            algorithm_best in reference_best
            and math.isclose(
                algorithm_score,
                max_score,
                rel_tol=1e-12,
                abs_tol=1e-12,
            )
        )

        print("=" * 90)

        if score_matches:
            print("RESULT: PASS")
            print(
                "The InformationGainDistanceExplorer selected "
                "a frontier with the globally maximum "
                "independently calculated IG/distance score."
            )
        else:
            print("RESULT: FAIL")
            print(
                "The algorithm selection does not match "
                "the independent reference calculation."
            )

        print("=" * 90)
        print()

        # ------------------------------------------------------------------
        # Top 10 candidates
        # ------------------------------------------------------------------

        ranked = sorted(
            reference_scores.items(),
            key=lambda item: (-item[1], item[0]),
        )

        print(
            "Top 10 frontier scores:"
        )

        print(
            f"{'Rank':>4} "
            f"{'Frontier':>14} "
            f"{'IG':>8} "
            f"{'Distance(m)':>14} "
            f"{'IG/d':>14}"
        )

        print("-" * 65)

        for rank, (frontier, score) in enumerate(
            ranked[:10],
            start=1,
        ):
            gain, distance_cells, distance_m = (
                reference_details[frontier]
            )

            marker = (
                " <-- SELECTED"
                if frontier == algorithm_best
                else ""
            )

            print(
                f"{rank:>4} "
                f"{str(frontier):>14} "
                f"{gain:>8} "
                f"{distance_m:>14.3f} "
                f"{score:>14.6f}"
                f"{marker}"
            )

        print()

        self.shutdown()

    def get_robot_grid_position(
        self,
        map_msg: OccupancyGrid,
    ) -> tuple[float, float] | None:
        """
        Get the latest robot position in occupancy-grid coordinates.
        """
        try:
            transform = self.tf_buffer.lookup_transform(
                map_msg.header.frame_id,
                "base_footprint",
                rclpy.time.Time(),
                timeout=Duration(seconds=2.0),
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

    @staticmethod
    def manual_information_gain(
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
        """
        Independent reference implementation for
        local information gain.
        """
        row, col = frontier

        information_radius = 2.0

        radius_cells = max(
            1,
            int(
                math.ceil(
                    information_radius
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
                distance_cells = math.sqrt(
                    (r - row) ** 2
                    + (c - col) ** 2
                )

                if distance_cells > radius_cells:
                    continue

                if map_array[r, c] == -1:
                    unknown_count += 1

        return unknown_count

    def shutdown(self) -> None:
        """Shutdown the validation node."""
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)

    node = InformationGainDistanceValidationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
