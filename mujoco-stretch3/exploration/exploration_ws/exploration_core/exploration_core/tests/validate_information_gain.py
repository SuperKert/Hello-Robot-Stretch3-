from __future__ import annotations

import math

import numpy as np
import rclpy

from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node

from exploration_core.information_gain.information_gain_explorer import (
    InformationGainExplorer,
)


class InformationGainValidationNode(Node):
    def __init__(self) -> None:
        super().__init__("information_gain_validation")

        self.received = False

        self.subscription = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            10,
        )

        self.explorer = InformationGainExplorer(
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

        self.received = True

        map_array = np.asarray(
            msg.data,
            dtype=np.int16,
        ).reshape(
            msg.info.height,
            msg.info.width,
        )

        resolution = msg.info.resolution

        frontiers = self.explorer.find_frontiers(
            map_array
        )

        print()
        print("=" * 80)
        print("INFORMATION GAIN SELECTION VALIDATION")
        print("=" * 80)
        print(
            f"Map size: {msg.info.width} x "
            f"{msg.info.height}"
        )
        print(
            f"Resolution: {resolution:.3f} m/cell"
        )
        print(
            f"Information radius: "
            f"{self.explorer.information_radius:.3f} m"
        )
        print(
            f"Frontier count: {len(frontiers)}"
        )
        print()

        if not frontiers:
            print("No frontiers found.")
            rclpy.shutdown()
            return

        # ------------------------------------------------------------------
        # Independent reference calculation for ALL frontiers
        # ------------------------------------------------------------------

        reference_scores: dict[tuple[int, int], int] = {}

        for frontier in frontiers:
            reference_scores[frontier] = (
                self.manual_information_gain(
                    map_array,
                    frontier,
                    resolution,
                )
            )

        max_gain = max(
            reference_scores.values()
        )

        reference_best = [
            frontier
            for frontier, gain
            in reference_scores.items()
            if gain == max_gain
        ]

        # ------------------------------------------------------------------
        # Algorithm selection
        # ------------------------------------------------------------------

        (
            algorithm_best,
            algorithm_gain,
            algorithm_distance,
        ) = self.explorer.choose_frontier(
            map_array,
            frontiers,
            resolution,
            (0.0, 0.0),
        )

        print(
            f"Reference maximum information gain: "
            f"{max_gain} cells"
        )

        print(
            "Reference best frontier(s):"
        )

        for frontier in reference_best:
            print(
                f"  {frontier} -> "
                f"{reference_scores[frontier]} cells"
            )

        print()

        print(
            "Algorithm selected frontier:"
        )
        print(
            f"  {algorithm_best} -> "
            f"{algorithm_gain:.0f} cells"
        )
        print(
            f"  reported distance: "
            f"{algorithm_distance:.3f} cells"
        )

        print()
        print("=" * 80)

        # ------------------------------------------------------------------
        # Validation
        # ------------------------------------------------------------------

        algorithm_matches_reference = (
            algorithm_best in reference_best
            and algorithm_gain == max_gain
        )

        if algorithm_matches_reference:
            print(
                "RESULT: PASS"
            )
            print(
                "The InformationGainExplorer selected "
                "a frontier with the globally maximum "
                "independently calculated information gain."
            )
        else:
            print(
                "RESULT: FAIL"
            )
            print(
                "The InformationGainExplorer selection "
                "does not match the independent reference."
            )

        print("=" * 80)
        print()

        # ------------------------------------------------------------------
        # Show top candidates for transparency
        # ------------------------------------------------------------------

        print(
            "Top 10 frontier information-gain scores:"
        )
        print(
            f"{'Rank':>4} "
            f"{'Frontier':>14} "
            f"{'Information Gain':>18}"
        )
        print("-" * 45)

        ranked = sorted(
            reference_scores.items(),
            key=lambda item: (-item[1], item[0]),
        )

        for rank, (frontier, gain) in enumerate(
            ranked[:10],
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
                f"{gain:>18}"
                f"{marker}"
            )

        print()

        rclpy.shutdown()

    @staticmethod
    def manual_information_gain(
        map_array: np.ndarray,
        frontier: tuple[int, int],
        resolution: float,
    ) -> int:
        """
        Independent reference implementation.

        This deliberately does not call
        InformationGainExplorer.estimate_information_gain().
        """
        row, col = frontier

        information_radius = 2.0

        radius_cells = max(
            1,
            int(
                math.ceil(
                    information_radius / resolution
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


def main(args=None) -> None:
    rclpy.init(args=args)

    node = InformationGainValidationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
