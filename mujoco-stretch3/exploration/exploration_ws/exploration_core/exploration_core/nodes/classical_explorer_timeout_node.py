from __future__ import annotations
import math


import rclpy
import tf2_ros

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

from exploration_core.baseline.classical_explorer import (
    ClassicalFrontierExplorer,
)


class ClassicalExplorerTimeoutNode(Node):
    """
    Classical nearest-frontier explorer with navigation timeout handling.

    This node intentionally keeps the same frontier selection algorithm as
    the validated classical baseline. The only addition is recovery logic
    for navigation goals that remain active for too long or fail.
    """

    def __init__(self) -> None:
        super().__init__("classical_explorer_timeout")

        self.get_logger().info(
            "Classical Explorer with timeout handling started"
        )

        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("exploration_period", 5.0)
        self.declare_parameter("navigation_timeout", 60.0)

        map_topic = self.get_parameter("map_topic").value
        exploration_period = float(
            self.get_parameter("exploration_period").value
        )
        self.navigation_timeout = float(
            self.get_parameter("navigation_timeout").value
        )

        self.explorer = ClassicalFrontierExplorer()
        self.map_data: OccupancyGrid | None = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self,
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self.map_callback,
            10,
        )

        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose",
        )

        self.goal_active = False
        self.goal_canceling = False
        self.goal_handle = None
        self.goal_start_time = None

        self.timer = self.create_timer(
            exploration_period,
            self.explore,
        )

        self.get_logger().info(
            f"Listening to {map_topic}; "
            f"exploration period={exploration_period:.1f}s; "
            f"navigation timeout={self.navigation_timeout:.1f}s"
        )

    def map_callback(self, msg: OccupancyGrid) -> None:
        """Store the latest occupancy map."""
        self.map_data = msg

    def get_robot_grid_position(
        self,
        map_msg: OccupancyGrid,
    ) -> tuple[float, float] | None:
        """Return the latest robot position in occupancy-grid coordinates."""
        map_frame = map_msg.header.frame_id

        try:
            transform = self.tf_buffer.lookup_transform(
                map_frame,
                "base_link",
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0),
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

        robot_x = transform.transform.translation.x
        robot_y = transform.transform.translation.y

        origin_x = map_msg.info.origin.position.x
        origin_y = map_msg.info.origin.position.y
        resolution = map_msg.info.resolution

        robot_col = (robot_x - origin_x) / resolution
        robot_row = (robot_y - origin_y) / resolution

        return robot_row, robot_col

    def navigate_to(self, x: float, y: float) -> None:
        """Send a navigation goal to Nav2."""
        if self.goal_active or self.goal_canceling:
            return

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = "map"
        goal_msg.header.stamp = self.get_clock().now().to_msg()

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
            f"Sending navigation goal: x={x:.3f}, y={y:.3f}"
        )

        if not self.nav_to_pose_client.wait_for_server(
            timeout_sec=1.0
        ):
            self.get_logger().warning(
                "Nav2 NavigateToPose action server not available"
            )
            return

        send_goal_future = (
            self.nav_to_pose_client.send_goal_async(nav_goal)
        )

        send_goal_future.add_done_callback(
            self.goal_response_callback
        )

    def goal_response_callback(self, future) -> None:
        """Handle the Nav2 goal response."""
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"Failed to send navigation goal: {exc}"
            )
            self.goal_active = False
            return

        if not goal_handle.accepted:
            self.get_logger().warning(
                "Navigation goal rejected"
            )
            self.goal_active = False
            return

        self.goal_handle = goal_handle
        self.goal_active = True
        self.goal_canceling = False
        self.goal_start_time = self.get_clock().now()

        self.get_logger().info(
            "Navigation goal accepted"
        )

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            self.navigation_complete_callback
        )

    def cancel_navigation_goal(self) -> None:
        """Cancel the currently active navigation goal."""
        if self.goal_handle is None:
            self.goal_active = False
            return

        if self.goal_canceling:
            return

        self.goal_canceling = True

        self.get_logger().warning(
            f"Navigation goal exceeded timeout "
            f"({self.navigation_timeout:.1f}s); "
            "requesting cancellation"
        )

        cancel_future = self.goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(
            self.cancel_complete_callback
        )

    def cancel_complete_callback(self, future) -> None:
        """Handle completion of a navigation cancellation request."""
        try:
            cancel_response = future.result()

            if cancel_response.goals_canceling:
                self.get_logger().info(
                    "Navigation goal cancellation requested successfully"
                )
            else:
                self.get_logger().warning(
                    "Nav2 did not confirm the navigation goal cancellation"
                )

        except Exception as exc:
            self.get_logger().error(
                f"Failed to cancel navigation goal: {exc}"
            )

        self.goal_canceling = False

        # The result callback will normally reset goal_active once Nav2
        # reports the final canceled status.
        if self.goal_handle is None:
            self.goal_active = False

    def navigation_complete_callback(self, future) -> None:
        """Handle the final Nav2 navigation result."""
        self.goal_active = False
        self.goal_canceling = False
        self.goal_start_time = None
        self.goal_handle = None

        try:
            result = future.result()

            status = result.status

            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(
                    "Navigation result: SUCCEEDED"
                )

            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warning(
                    "Navigation result: CANCELED"
                )

            elif status == GoalStatus.STATUS_ABORTED:
                self.get_logger().warning(
                    "Navigation result: ABORTED"
                )

            else:
                self.get_logger().warning(
                    f"Navigation result: status={status}"
                )

        except Exception as exc:
            self.get_logger().error(
                f"Navigation result failed: {exc}"
            )

    def explore(self) -> None:
        """Run one classical exploration cycle with timeout handling."""
        if self.map_data is None:
            self.get_logger().warning(
                "No map data available"
            )
            return

        if self.goal_canceling:
            self.get_logger().info(
                "Navigation cancellation in progress; waiting"
            )
            return

        if self.goal_active:
            if self.goal_start_time is None:
                self.get_logger().warning(
                    "Goal is active but has no start time; resetting state"
                )
                self.goal_active = False
                self.goal_handle = None
                return

            elapsed = (
                self.get_clock().now() - self.goal_start_time
            ).nanoseconds / 1e9

            if elapsed >= self.navigation_timeout:
                self.cancel_navigation_goal()
                return

            self.get_logger().info(
                "Navigation goal is still active; "
                f"elapsed={elapsed:.1f}s"
            )
            return

        robot_position = self.get_robot_grid_position(
            self.map_data
        )

        if robot_position is None:
            return

        result = self.explorer.explore_once(
            self.map_data,
            robot_position,
        )

        self.get_logger().info(
            "Exploration cycle: "
            f"frontiers={len(result['frontiers'])}, "
            f"map_conversion="
            f"{result['map_conversion_time']:.4f}s, "
            f"detection="
            f"{result['frontier_detection_time']:.4f}s, "
            f"selection="
            f"{result['frontier_selection_time']:.4f}s, "
            f"total="
            f"{result['total_time']:.4f}s"
        )

        if result["selected_frontier"] is None:
            self.get_logger().info(
                "No unvisited frontier available"
            )
            return

        goal_x, goal_y = result["goal"]

        self.get_logger().info(
            "Selected nearest frontier: "
            f"grid={result['selected_frontier']}, "
            f"distance={result['distance']:.3f} cells, "
            f"goal=({goal_x:.3f}, {goal_y:.3f})"
        )

        self.navigate_to(goal_x, goal_y)


def main(args=None) -> None:
    rclpy.init(args=args)

    node = ClassicalExplorerTimeoutNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(
            "Classical exploration with timeout handling "
            "stopped by user"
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
