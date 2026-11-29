from collections import deque

import numpy as np


UNKNOWN = -1
FREE_MIN = 0
FREE_MAX = 64
OCCUPIED_MIN = 65


class LidarFrontierDetector:
    """Detect frontier regions from a ROS OccupancyGrid message."""

    def __init__(self, min_frontier_size=5):
        self.min_frontier_size = int(min_frontier_size)

    def detect(self, map_msg):
        width = map_msg.info.width
        height = map_msg.info.height
        resolution = map_msg.info.resolution

        data = np.asarray(map_msg.data, dtype=np.int16)
        grid = data.reshape((height, width))

        frontier_mask = np.zeros((height, width), dtype=bool)

        # A frontier is a free cell adjacent to at least one unknown cell.
        for y in range(height):
            for x in range(width):
                if not (FREE_MIN <= grid[y, x] <= FREE_MAX):
                    continue

                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue

                        nx = x + dx
                        ny = y + dy

                        if 0 <= nx < width and 0 <= ny < height:
                            if grid[ny, nx] == UNKNOWN:
                                frontier_mask[y, x] = True
                                break

                    if frontier_mask[y, x]:
                        break

        visited = np.zeros_like(frontier_mask, dtype=bool)
        clusters = []

        for y in range(height):
            for x in range(width):
                if not frontier_mask[y, x] or visited[y, x]:
                    continue

                cluster = []
                queue = deque([(x, y)])
                visited[y, x] = True

                while queue:
                    cx, cy = queue.popleft()
                    cluster.append((cx, cy))

                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dx == 0 and dy == 0:
                                continue

                            nx = cx + dx
                            ny = cy + dy

                            if (
                                0 <= nx < width
                                and 0 <= ny < height
                                and frontier_mask[ny, nx]
                                and not visited[ny, nx]
                            ):
                                visited[ny, nx] = True
                                queue.append((nx, ny))

                if len(cluster) >= self.min_frontier_size:
                    clusters.append(cluster)

        return clusters

    @staticmethod
    def grid_to_world(map_msg, x, y):
        origin_x = map_msg.info.origin.position.x
        origin_y = map_msg.info.origin.position.y
        resolution = map_msg.info.resolution

        return (
            origin_x + (x + 0.5) * resolution,
            origin_y + (y + 0.5) * resolution,
        )
