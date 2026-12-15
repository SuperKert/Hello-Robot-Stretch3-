from __future__ import annotations

import math
import time

import numpy as np
import rclpy
import tf2_ros

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node

from exploration_core.bayesian.bayesian_explorer import (
    BayesianExplorer,
)
from exploration_core.bayesian_clustered.bayesian_clustered_explorer import (
    BayesianClusteredExplorer,
)


class BayesianClusteringValidationNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "bayesian_clustering_validation"
        )

        self.finished = False

        self.information_radius = 2.0
        self.range_decay = 0.20
        self.sensor_probability = 0.95
        self.candidates_per_cluster = 3

        self.reference_explorer = BayesianExplorer(
            information_radius=self.information_radius,
            range_decay=self.range_decay,
            sensor_probability=self.sensor_probability,
        )

        self.clustered_explorer = (
            BayesianClusteredExplorer(
                information_radius=self.information_radius,
                range_decay=self.range_decay,
                sensor_probability=self.sensor_probability,
                candidates_per_cluster=(
                    self.candidates_per_cluster
                ),
            )
        )

        self.tf_buffer = tf2_ros.Buffer()

        self.tf_listener = (
            tf2_ros.TransformListener(
                self.tf_buffer,
                self,
            )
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

        resolution = msg.info.resolution

        print()
        print("=" * 110)
        print(
            "BAYESIAN FRONTIER CLUSTERING VALIDATION"
        )
        print("=" * 110)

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
            f"{self.information_radius:.2f} m"
        )

        print(
            f"Range decay: "
            f"{self.range_decay:.2f}"
        )

        print(
            f"Sensor probability: "
            f"{self.sensor_probability:.2f}"
        )

        print(
            f"Candidates per cluster: "
            f"{self.candidates_per_cluster}"
        )

        print(
            f"Robot grid position: "
            f"({robot_position[0]:.3f}, "
            f"{robot_position[1]:.3f})"
        )

        # ==============================================================
        # Bayesian reference frontier set
        # ==============================================================

        reference_frontiers = (
            self.reference_explorer.find_frontiers(
                map_array,
                robot_position,
            )
        )

        print()
        print(
            "Bayesian REFERENCE"
        )
        print("-" * 110)

        print(
            f"Reachable frontier cells: "
            f"{len(reference_frontiers)}"
        )

        # ==============================================================
        # Full Bayesian reference evaluation
        # ==============================================================

        reference_scores: dict[
            tuple[int, int],
            dict,
        ] = {}

        reference_start = time.perf_counter()

        for frontier in reference_frontiers:
            eig = (
                self.reference_expected_information_gain(
                    map_array,
                    frontier,
                    resolution,
                )
            )

            distance_cells = math.hypot(
                robot_position[0] - frontier[0],
                robot_position[1] - frontier[1],
            )

            distance_m = (
                distance_cells
                * resolution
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
                    resolution,
                )
            )

            visible_unknown = (
                self.reference_visible_unknown_count(
                    map_array,
                    frontier,
                    resolution,
                )
            )

            reference_scores[frontier] = {
                "eig": eig,
                "distance_m": distance_m,
                "score": score,
                "unknown": unknown_cells,
                "visible": visible_unknown,
            }

        reference_time = (
            time.perf_counter()
            - reference_start
        )

        reference_ranked = sorted(
            reference_scores.items(),
            key=lambda item: (
                -item[1]["score"],
                item[0],
            ),
        )

        reference_best = (
            reference_ranked[0][0]
        )

        reference_data = (
            reference_scores[
                reference_best
            ]
        )

        print(
            f"Reference evaluation time: "
            f"{reference_time:.4f}s"
        )

        print(
            f"Reference best frontier: "
            f"{reference_best}"
        )

        print(
            f"Reference EIG/d: "
            f"{reference_data['score']:.6f}"
        )

        # ==============================================================
        # Bayesian clustering
        # ==============================================================

        clustered_frontiers = (
            self.clustered_explorer.find_frontiers(
                map_array,
                robot_position,
            )
        )

        clustering_start = time.perf_counter()

        clusters = (
            self.clustered_explorer.cluster_frontiers(
                clustered_frontiers
            )
        )

        clustering_time = (
            time.perf_counter()
            - clustering_start
        )

        candidate_start = time.perf_counter()

        candidates = (
            self.clustered_explorer.select_cluster_candidates(
                clusters,
                map_array,
                resolution,
                robot_position,
            )
        )

        candidate_time = (
            time.perf_counter()
            - candidate_start
        )

        # ==============================================================
        # Bayesian clustered candidate evaluation
        # ==============================================================

        clustered_scores: dict[
            tuple[int, int],
            dict,
        ] = {}

        clustered_start = time.perf_counter()

        for frontier in candidates:
            eig, unknown_count, visible_count = (
                self.clustered_explorer
                .estimate_expected_information_gain(
                    map_array,
                    frontier,
                    resolution,
                )
            )

            distance_cells = math.hypot(
                robot_position[0] - frontier[0],
                robot_position[1] - frontier[1],
            )

            distance_m = (
                distance_cells
                * resolution
            )

            if distance_m > 0.0:
                score = (
                    eig
                    / distance_m
                )
            else:
                score = math.inf

            clustered_scores[frontier] = {
                "eig": eig,
                "distance_m": distance_m,
                "score": score,
                "unknown": unknown_count,
                "visible": visible_count,
            }

        clustered_time = (
            time.perf_counter()
            - clustered_start
        )

        clustered_ranked = sorted(
            clustered_scores.items(),
            key=lambda item: (
                -item[1]["score"],
                item[0],
            ),
        )

        clustered_best = (
            clustered_ranked[0][0]
            if clustered_ranked
            else None
        )

        clustered_data = (
            clustered_scores[
                clustered_best
            ]
            if clustered_best is not None
            else None
        )

        print()
        print(
            "Bayesian CLUSTERED"
        )
        print("-" * 110)

        print(
            f"Reachable frontier cells: "
            f"{len(clustered_frontiers)}"
        )

        print(
            f"Frontier clusters: "
            f"{len(clusters)}"
        )

        print(
            f"Bayesian candidates: "
            f"{len(candidates)}"
        )

        print(
            f"Clustering time: "
            f"{clustering_time:.4f}s"
        )

        print(
            f"Candidate selection time: "
            f"{candidate_time:.4f}s"
        )

        print(
            f"Bayesian candidate evaluation: "
            f"{clustered_time:.4f}s"
        )

        if clustered_best is not None:
            print(
                f"Clustered best frontier: "
                f"{clustered_best}"
            )

            print(
                f"Clustered EIG/d: "
                f"{clustered_data['score']:.6f}"
            )

        # ==============================================================
        # Reduction statistics
        # ==============================================================

        if len(reference_frontiers) > 0:
            reduction = (
                1.0
                - (
                    len(candidates)
                    / len(reference_frontiers)
                )
            ) * 100.0
        else:
            reduction = 0.0

        if clustered_time > 0.0:
            speedup = (
                reference_time
                / clustered_time
            )
        else:
            speedup = math.inf

        print()
        print(
            "REDUCTION / SPEEDUP"
        )
        print("-" * 110)

        print(
            f"Frontiers: "
            f"{len(reference_frontiers)}"
            f" -> "
            f"{len(candidates)}"
        )

        print(
            f"Candidate reduction: "
            f"{reduction:.2f}%"
        )

        print(
            f"Reference Bayesian evaluation: "
            f"{reference_time:.4f}s"
        )

        print(
            f"Bayesian clustering evaluation: "
            f"{clustered_time:.4f}s"
        )

        print(
            f"Evaluation speedup: "
            f"{speedup:.2f}x"
        )

        # ==============================================================
        # Selection preservation
        # ==============================================================

        exact_match = (
            clustered_best
            == reference_best
        )

        same_cluster = False

        if clustered_best is not None:
            for cluster in clusters:
                cluster_set = set(cluster)

                if (
                    reference_best in cluster_set
                    and clustered_best in cluster_set
                ):
                    same_cluster = True
                    break

        if (
            clustered_best is not None
            and clustered_best in reference_scores
        ):
            retained_score = (
                clustered_scores[
                    clustered_best
                ]["score"]
                / reference_data["score"]
                if reference_data["score"] > 0.0
                else 0.0
            )
        else:
            retained_score = 0.0

        print()
        print(
            "SELECTION PRESERVATION"
        )
        print("-" * 110)

        print(
            f"Exact frontier match: "
            f"{'YES' if exact_match else 'NO'}"
        )

        print(
            f"Same frontier cluster: "
            f"{'YES' if same_cluster else 'NO'}"
        )

        print(
            f"Selected score / global score: "
            f"{retained_score:.4f}"
        )

        # ==============================================================
        # Final result
        # ==============================================================

        print()
        print("=" * 110)

        if exact_match:
            print(
                "RESULT: PASS"
            )
            print(
                "Bayesian cluster candidate reduction preserved "
                "the exact globally optimal frontier."
            )

        elif same_cluster:
            print(
                "RESULT: PASS WITH CLUSTER EQUIVALENCE"
            )
            print(
                "Bayesian clustering selected a different frontier cell "
                "within the same frontier cluster as the "
                "global Bayesian optimum."
            )

        else:
            print(
                "RESULT: REVIEW"
            )
            print(
                "Bayesian clustering reduced the candidate set, but the "
                "selected frontier differs from Bayesian "
                "reference and belongs to a different cluster."
            )

        print("=" * 110)
        print()

        print(
            "Top 10 Bayesian reference frontiers:"
        )

        print(
            f"{'Rank':>4} "
            f"{'Frontier':>14} "
            f"{'EIG':>12} "
            f"{'Distance':>10} "
            f"{'EIG/d':>12}"
        )

        print("-" * 65)

        for rank, (frontier, data) in enumerate(
            reference_ranked[:10],
            start=1,
        ):
            marker = (
                " <-- REF"
                if frontier == reference_best
                else ""
            )

            print(
                f"{rank:>4} "
                f"{str(frontier):>14} "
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
        Independent Bayesian EIG calculation.
        Does not call BayesianExplorer or
        BayesianClusteredExplorer scoring methods.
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

        eig = 0.0

        for r in range(
            max(
                0,
                row - radius_cells,
            ),
            min(
                rows,
                row + radius_cells + 1,
            ),
        ):
            for c in range(
                max(
                    0,
                    col - radius_cells,
                ),
                min(
                    cols,
                    col + radius_cells + 1,
                ),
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
                        -self.range_decay
                        * (
                            distance_m
                            - 1.0
                        )
                    )

                eig += (
                    p_range
                    * self.sensor_probability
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
                    self.information_radius
                    / resolution
                )
            ),
        )

        rows, cols = map_array.shape

        count = 0

        for r in range(
            max(
                0,
                row - radius_cells,
            ),
            min(
                rows,
                row + radius_cells + 1,
            ),
        ):
            for c in range(
                max(
                    0,
                    col - radius_cells,
                ),
                min(
                    cols,
                    col + radius_cells + 1,
                ),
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
                    self.information_radius
                    / resolution
                )
            ),
        )

        rows, cols = map_array.shape

        count = 0

        for r in range(
            max(
                0,
                row - radius_cells,
            ),
            min(
                rows,
                row + radius_cells + 1,
            ),
        ):
            for c in range(
                max(
                    0,
                    col - radius_cells,
                ),
                min(
                    cols,
                    col + radius_cells + 1,
                ),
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
                    timeout=Duration(
                        seconds=2.0
                    ),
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

        resolution = (
            map_msg.info.resolution
        )

        robot_col = (
            robot_x - origin_x
        ) / resolution

        robot_row = (
            robot_y - origin_y
        ) / resolution

        return robot_row, robot_col


def main(args=None) -> None:
    rclpy.init(args=args)

    node = BayesianClusteringValidationNode()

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
