from __future__ import annotations
import math

import rclpy
import tf2_ros

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

from exploration_core.baseline.classical_explorer import (
    ClassicalFrontierExplorer,
)


class ClassicalExplorerNode(Node):
    """ROS 2 node implementing the classical nearest-frontier baseline."""

    def __init__(self) -> None:
        super().__init__("classical_explorer")

        self.get_logger().info("Classical Explorer Node Started")

        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("exploration_period", 5.0)

        map_topic = self.get_parameter("map_topic").value
        exploration_period = self.get_parameter(
            "exploration_period"
        ).value

        self.explorer = ClassicalFrontierExplorer()

        self.map_data: OccupancyGrid | None = None

        # TF buffer and listener for obtaining the current robot pose.
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self,
        )

        # Occupancy map subscription.
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self.map_callback,
            10,
        )

        # Nav2 NavigateToPose action client.
        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            "navigate_to_pose",
        )

        # Prevent sending a new goal while the previous goal is active.
        self.goal_active = False

        self.timer = self.create_timer(
            exploration_period,
            self.explore,
        )

        self.get_logger().info(
            f"Listening to {map_topic}; "
            f"exploration period={exploration_period:.1f}s"
        )

    def map_callback(self, msg: OccupancyGrid) -> None:
        """Store the latest occupancy grid."""
        self.map_data = msg

    def get_robot_grid_position(
        self,
        map_msg: OccupancyGrid,
    ) -> tuple[float, float] | None:
        """
        Get the latest robot position in occupancy-grid coordinates.
        The transform lookup requests the latest available
        map -> base_link transform.
        """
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

        self.goal_active = True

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

        self.get_logger().info("Navigation goal accepted")

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            self.navigation_complete_callback
        )

    def navigation_complete_callback(self, future) -> None:
        """Handle the result of the Nav2 navigation action."""
        self.goal_active = False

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

    def explore(self) -> None:
        """Run one classical exploration cycle."""
        if self.map_data is None:
            self.get_logger().warning(
                "No map data available"
            )
            return

        if self.goal_active:
            self.get_logger().info(
                "Navigation goal is still active; "
                "waiting for completion"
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

        self.navigate_to(
            goal_x,
            goal_y,
        )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = ClassicalExplorerNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info(
            "Classical exploration stopped by user"
        )

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
