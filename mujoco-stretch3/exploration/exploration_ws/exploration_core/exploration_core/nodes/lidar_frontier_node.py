import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node

from exploration_interfaces.msg import Frontier, FrontierArray

from exploration_core.frontier.lidar_frontier_detector import (
    LidarFrontierDetector,
)


class LidarFrontierNode(Node):
    """ROS 2 node publishing frontier candidates from /map."""

    def __init__(self):
        super().__init__("lidar_frontier_detector")

        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("frontier_topic", "/frontiers")
        self.declare_parameter("min_frontier_size", 5)

        map_topic = self.get_parameter("map_topic").value
        frontier_topic = self.get_parameter("frontier_topic").value
        min_frontier_size = self.get_parameter("min_frontier_size").value

        self.detector = LidarFrontierDetector(
            min_frontier_size=min_frontier_size
        )

        self.publisher = self.create_publisher(
            FrontierArray,
            frontier_topic,
            10,
        )

        self.subscription = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self.map_callback,
            10,
        )

        self.get_logger().info(
            f"Listening to {map_topic}; publishing {frontier_topic}"
        )

    def map_callback(self, msg):
        clusters = self.detector.detect(msg)

        output = FrontierArray()
        output.header = msg.header

        for frontier_id, cluster in enumerate(clusters):
            world_points = [
                self.detector.grid_to_world(msg, x, y)
                for x, y in cluster
            ]

            centroid_x = sum(p[0] for p in world_points) / len(world_points)
            centroid_y = sum(p[1] for p in world_points) / len(world_points)

            frontier = Frontier()
            frontier.id = frontier_id
            frontier.centroid.x = centroid_x
            frontier.centroid.y = centroid_y
            frontier.centroid.z = 0.0

            frontier.size = (
                len(cluster) * msg.info.resolution
            )

            frontier.distance = math.nan
            frontier.score = 0.0
            frontier.selected = False

            output.frontiers.append(frontier)

        self.publisher.publish(output)

        self.get_logger().info(
            f"Detected {len(clusters)} frontier regions"
        )


def main(args=None):
    rclpy.init(args=args)

    node = LidarFrontierNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
