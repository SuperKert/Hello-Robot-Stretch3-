from __future__ import annotations
import math

import hashlib
import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor

import rclpy
import tf2_ros

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

from exploration_core.bayesian.bayesian_explorer import (
    BayesianExplorer,
)


class BayesianExplorerNode(Node):
    """
    ROS 2 node for Bayesian frontier exploration.

    Frontier utility:

        score = EIG / distance

    Bayesian calculations are executed in a background worker so that
    ROS 2 navigation callbacks, timers and action handling remain
    responsive.

    Parameters:
        information_radius
        range_decay
        sensor_probability
        navigation_timeout
        exploration_period
    """

    def __init__(self) -> None:
        super().__init__("bayesian_explorer")

        self.get_logger().info(
            "Bayesian Explorer Node Started"
        )

        # --------------------------------------------------------------
        # Parameters
        # --------------------------------------------------------------

        self.declare_parameter(
            "map_topic",
            "/map",
        )

        self.declare_parameter(
            "exploration_period",
            5.0,
        )

        self.declare_parameter(
            "information_radius",
            2.0,
        )

        self.declare_parameter(
            "range_decay",
            0.20,
        )

        self.declare_parameter(
            "sensor_probability",
            0.95,
        )

        self.declare_parameter(
            "navigation_timeout",
            15.0,
        )

        map_topic = self.get_parameter(
            "map_topic"
        ).value

        exploration_period = float(
            self.get_parameter(
                "exploration_period"
            ).value
        )

        information_radius = float(
            self.get_parameter(
                "information_radius"
            ).value
        )

        range_decay = float(
            self.get_parameter(
                "range_decay"
            ).value
        )

        sensor_probability = float(
            self.get_parameter(
                "sensor_probability"
            ).value
        )

        self.navigation_timeout = float(
            self.get_parameter(
                "navigation_timeout"
            ).value
        )

        # --------------------------------------------------------------
        # Bayesian algorithmic core
        # --------------------------------------------------------------

        self.explorer = BayesianExplorer(
            information_radius=information_radius,
            range_decay=range_decay,
            sensor_probability=sensor_probability,
        )

        # --------------------------------------------------------------
        # Map / TF
        # --------------------------------------------------------------

        self.map_data: OccupancyGrid | None = None

        self.tf_buffer = tf2_ros.Buffer()

        self.tf_listener = (
            tf2_ros.TransformListener(
                self.tf_buffer,
                self,
            )
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self.map_callback,
            10,
        )

        # --------------------------------------------------------------
        # Nav2
        # --------------------------------------------------------------

        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose",
        )

        self.goal_active = False
        self.goal_pending = False
        self.goal_canceling = False

        self.goal_handle = None
        self.goal_start_time = None

        # --------------------------------------------------------------
        # Bayesian background worker
        #
        # IMPORTANT:
        # Do not call this self.executor because rclpy.Node already
        # exposes an executor-related attribute.
        # --------------------------------------------------------------

        self.bayesian_executor = ThreadPoolExecutor(
            max_workers=1,
            thread_name_prefix="bayesian_worker",
        )

        self.calculation_future: Future | None = None

        self.calculation_lock = threading.Lock()

        self.calculation_running = False

        self.last_map_hash: str | None = None

        self.last_robot_position: (
            tuple[float, float] | None
        ) = None

        self.cached_result: dict | None = None

        self.map_version = 0

        self.pending_map_version = -1

        # --------------------------------------------------------------
        # Exploration timer
        # --------------------------------------------------------------

        self.timer = self.create_timer(
            exploration_period,
            self.explore,
        )

        self.get_logger().info(
            f"Listening to {map_topic}; "
            f"exploration period="
            f"{exploration_period:.1f}s; "
            f"information radius="
            f"{information_radius:.2f}m; "
            f"range decay="
            f"{range_decay:.2f}; "
            f"sensor probability="
            f"{sensor_probability:.2f}; "
            f"navigation timeout="
            f"{self.navigation_timeout:.1f}s"
        )

    # ==================================================================
    # MAP
    # ==================================================================

    def map_callback(
        self,
        msg: OccupancyGrid,
    ) -> None:
        """Store the latest occupancy map."""
        self.map_data = msg

        self.map_version += 1

    def get_map_hash(
        self,
        map_msg: OccupancyGrid,
    ) -> str:
        """Return a hash representing the current occupancy grid."""
        return hashlib.sha1(
            bytes(map_msg.data)
        ).hexdigest()

    # ==================================================================
    # TF
    # ==================================================================

    def get_robot_grid_position(
        self,
        map_msg: OccupancyGrid,
    ) -> tuple[float, float] | None:
        """
        Get the latest robot position in occupancy-grid coordinates.
        """
        try:
            transform = (
                self.tf_buffer.lookup_transform(
                    map_msg.header.frame_id,
                    "base_link",
                    rclpy.time.Time(),
                    timeout=Duration(
                        seconds=0.2
                    ),
                )
            )

        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            self.get_logger().warning(
                f"Could not determine robot pose: {exc}"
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

    # ==================================================================
    # NAV2
    # ==================================================================

    def navigate_to(
        self,
        x: float,
        y: float,
    ) -> None:
        """Send a NavigateToPose goal."""
        if (
            self.goal_active
            or self.goal_pending
            or self.goal_canceling
        ):
            return

        goal_msg = PoseStamped()

        goal_msg.header.frame_id = "map"

        goal_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.position.z = 0.0

        try:
            robot_transform = self.tf_buffer.lookup_transform(
                goal_msg.header.frame_id,
                "base_link",
                rclpy.time.Time(),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            self.get_logger().warning(
                f"Could not determine robot pose for goal orientation: {exc}"
            )
            return

        robot_x = robot_transform.transform.translation.x
        robot_y = robot_transform.transform.translation.y
        goal_yaw = math.atan2(y - robot_y, x - robot_x)
        goal_msg.pose.orientation.x = 0.0
        goal_msg.pose.orientation.y = 0.0
        goal_msg.pose.orientation.z = math.sin(goal_yaw / 2.0)
        goal_msg.pose.orientation.w = math.cos(goal_yaw / 2.0)
        self.get_logger().info(
            f"Frontier goal heading: yaw={goal_yaw:.3f} rad"
        )

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_msg

        self.get_logger().info(
            f"Sending navigation goal: "
            f"x={x:.3f}, y={y:.3f}"
        )

        if not self.nav_to_pose_client.wait_for_server(
            timeout_sec=0.5
        ):
            self.get_logger().warning(
                "Nav2 NavigateToPose action server "
                "not available"
            )
            return

        self.goal_pending = True

        send_goal_future = (
            self.nav_to_pose_client.send_goal_async(
                nav_goal
            )
        )

        send_goal_future.add_done_callback(
            self.goal_response_callback
        )

    def goal_response_callback(
        self,
        future,
    ) -> None:
        """Handle the Nav2 goal response."""
        self.goal_pending = False

        try:
            goal_handle = future.result()

        except Exception as exc:
            self.goal_active = False

            self.get_logger().error(
                f"Failed to send navigation goal: {exc}"
            )
            return

        if not goal_handle.accepted:
            self.goal_active = False

            self.get_logger().warning(
                "Navigation goal rejected"
            )
            return

        self.goal_handle = goal_handle
        self.goal_active = True
        self.goal_canceling = False

        self.goal_start_time = (
            self.get_clock().now()
        )

        self.get_logger().info(
            "Navigation goal accepted"
        )

        result_future = (
            goal_handle.get_result_async()
        )

        result_future.add_done_callback(
            self.navigation_complete_callback
        )

    def cancel_navigation_goal(
        self,
    ) -> None:
        """Request cancellation of the active Nav2 goal."""
        if self.goal_handle is None:
            self.goal_active = False
            return

        if self.goal_canceling:
            return

        self.goal_canceling = True

        self.get_logger().warning(
            "Navigation goal exceeded timeout "
            f"({self.navigation_timeout:.1f}s); "
            "requesting cancellation"
        )

        cancel_future = (
            self.goal_handle.cancel_goal_async()
        )

        cancel_future.add_done_callback(
            self.cancel_complete_callback
        )

    def cancel_complete_callback(
        self,
        future,
    ) -> None:
        """Handle Nav2 goal cancellation response."""
        try:
            cancel_response = future.result()

            if cancel_response.goals_canceling:
                self.get_logger().info(
                    "Navigation goal cancellation "
                    "requested successfully"
                )
            else:
                self.get_logger().warning(
                    "Nav2 did not confirm the "
                    "navigation goal cancellation"
                )

        except Exception as exc:
            self.get_logger().error(
                f"Failed to cancel navigation goal: {exc}"
            )

        self.goal_canceling = False

    def navigation_complete_callback(
        self,
        future,
    ) -> None:
        """Handle the final Nav2 navigation result."""
        self.goal_active = False
        self.goal_pending = False
        self.goal_canceling = False
        self.goal_start_time = None
        self.goal_handle = None

        try:
            result = future.result()

            self.get_logger().info(
                f"Navigation result received: "
                f"status={result.status}"
            )

        except Exception as exc:
            self.get_logger().error(
                f"Navigation result failed: {exc}"
            )

    # ==================================================================
    # BAYESIAN BACKGROUND CALCULATION
    # ==================================================================

    def start_bayesian_calculation(
        self,
        map_msg: OccupancyGrid,
        robot_position: tuple[float, float],
        map_hash: str,
        map_version: int,
    ) -> None:
        """Submit Bayesian calculation to the worker thread."""
        with self.calculation_lock:
            if self.calculation_running:
                return

            self.calculation_running = True
            self.pending_map_version = map_version

        start_time = time.perf_counter()

        self.get_logger().info(
            "Starting Bayesian frontier calculation "
            "in background"
        )

        self.calculation_future = (
            self.bayesian_executor.submit(
                self.run_bayesian_calculation,
                map_msg,
                robot_position,
            )
        )

        self.calculation_future.add_done_callback(
            lambda future: (
                self.bayesian_calculation_done(
                    future,
                    map_hash,
                    map_version,
                    start_time,
                )
            )
        )

    def run_bayesian_calculation(
        self,
        map_msg: OccupancyGrid,
        robot_position: tuple[float, float],
    ) -> dict:
        """Execute the validated Bayesian algorithm."""
        result = self.explorer.explore_once(
            map_msg,
            robot_position,
        )

        # Store robot position so the node can determine whether
        # the cached result is still valid.
        result["robot_position"] = (
            robot_position
        )

        return result

    def bayesian_calculation_done(
        self,
        future: Future,
        map_hash: str,
        map_version: int,
        start_time: float,
    ) -> None:
        """Handle completion of Bayesian calculation."""
        elapsed = (
            time.perf_counter()
            - start_time
        )

        with self.calculation_lock:
            self.calculation_running = False

        try:
            result = future.result()

        except Exception as exc:
            self.get_logger().error(
                f"Bayesian calculation failed: {exc}"
            )
            return

        # Reject results calculated against an old map.
        if self.map_data is None:
            self.get_logger().warning(
		"Current map is unavailable; "
		"discarding Bayesian result"
            )
            return

        self.cached_result = result

        self.last_map_hash = map_hash

        self.last_robot_position = (
            result.get(
                "robot_position"
            )
        )

        self.get_logger().info(
            "Bayesian calculation completed: "
            f"time={elapsed:.4f}s, "
            f"frontiers="
            f"{len(result['frontiers'])}"
            f"map_version_at_start={map_version}, "
            f"current_map_version={self.map_version}"
        )

        if (
            self.goal_active
            or self.goal_pending
            or self.goal_canceling
        ):
            return

        self.send_result_to_navigation(
            result
        )

    def send_result_to_navigation(
        self,
        result: dict,
    ) -> None:
        """Send selected Bayesian frontier to Nav2."""
        if result["selected_frontier"] is None:
            self.get_logger().info(
                "No unvisited frontier available"
            )
            return

        goal = result["goal"]

        if goal is None:
            return

        goal_x, goal_y = goal

        self.get_logger().info(
            "Selected Bayesian frontier: "
            f"grid={result['selected_frontier']}, "
            f"unknown="
            f"{result['unknown_cells']} cells, "
            f"visible_unknown="
            f"{result['visible_unknown_cells']} cells, "
            f"EIG="
            f"{result['expected_information_gain']:.3f}, "
            f"distance="
            f"{result['distance_m']:.3f}m, "
            f"EIG/d="
            f"{result['score']:.3f}, "
            f"goal=({goal_x:.3f}, "
            f"{goal_y:.3f})"
        )

        self.navigate_to(
            goal_x,
            goal_y,
        )

    # ==================================================================
    # EXPLORATION LOOP
    # ==================================================================

    def explore(self) -> None:
        """
        Lightweight ROS timer callback.

        Bayesian computation is never performed directly in this
        callback.
        """
        if self.map_data is None:
            return

        # --------------------------------------------------------------
        # Cancellation in progress
        # --------------------------------------------------------------

        if self.goal_canceling:
            self.get_logger().info(
                "Navigation cancellation in progress; "
                "waiting"
            )
            return

        # --------------------------------------------------------------
        # Goal request waiting for Nav2 response
        # --------------------------------------------------------------

        if self.goal_pending:
            return

        # --------------------------------------------------------------
        # Active navigation goal
        # --------------------------------------------------------------

        if self.goal_active:
            if self.goal_start_time is None:
                self.get_logger().warning(
                    "Goal is active but has no start time; "
                    "resetting state"
                )

                self.goal_active = False
                self.goal_handle = None

                return

            elapsed = (
                self.get_clock().now()
                - self.goal_start_time
            ).nanoseconds / 1e9

            if (
                elapsed
                >= self.navigation_timeout
            ):
                self.cancel_navigation_goal()
                return

            self.get_logger().info(
                "Navigation goal is still active; "
                f"elapsed={elapsed:.1f}s"
            )

            return

        # --------------------------------------------------------------
        # Bayesian calculation already running
        # --------------------------------------------------------------

        with self.calculation_lock:
            if self.calculation_running:
                return

        robot_position = (
            self.get_robot_grid_position(
                self.map_data
            )
        )

        if robot_position is None:
            return

        map_hash = self.get_map_hash(
            self.map_data
        )

        # --------------------------------------------------------------
        # Start background calculation.
        # --------------------------------------------------------------

        start_time = time.perf_counter()

        self.start_bayesian_calculation(
            self.map_data,
            robot_position,
            map_hash,
            self.map_version,
        )

        self.get_logger().info(
            "Bayesian calculation submitted: "
            f"dispatch_time="
            f"{time.perf_counter() - start_time:.6f}s"
        )

    # ==================================================================
    # SHUTDOWN
    # ==================================================================

    def shutdown_worker(self) -> None:
        """Stop the Bayesian worker thread."""
        try:
            self.bayesian_executor.shutdown(
                wait=False,
                cancel_futures=True,
            )

        except TypeError:
            self.bayesian_executor.shutdown(
                wait=False
            )

    def destroy_node(self) -> bool:
        """Cleanly stop the Bayesian worker."""
        self.shutdown_worker()

        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)

    node = BayesianExplorerNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info(
            "Bayesian exploration stopped by user"
        )

    except RuntimeError as exc:
        if rclpy.ok():
            node.get_logger().error(
                f"Exploration node runtime error: {exc}"
            )

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
