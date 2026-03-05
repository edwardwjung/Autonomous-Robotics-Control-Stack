from __future__ import annotations

import random
from typing import List, Tuple

from common import OccupancyGrid, Pose2D


class SimWorld:
    def __init__(self, width: int = 30, height: int = 20, obstacle_count: int = 50) -> None:
        self.width = width
        self.height = height
        self.true_grid = OccupancyGrid(width=width, height=height)
        obstacles = set()
        while len(obstacles) < obstacle_count:
            obstacles.add((random.randint(1, width - 2), random.randint(1, height - 2)))
        self.true_grid.obstacles = sorted(obstacles)

    def lidar_scan(self, pose: Pose2D, radius: float = 6.0) -> List[Tuple[float, float, float]]:
        hits: List[Tuple[float, float, float]] = []
        for ox, oy in self.true_grid.obstacles:
            dx, dy = ox - pose.x, oy - pose.y
            if dx * dx + dy * dy <= radius * radius:
                intensity = max(0.0, 1.0 - ((dx * dx + dy * dy) ** 0.5) / radius)
                hits.append((float(ox), float(oy), intensity))
        return hits

    def noisy_pose_measurement(self, pose: Pose2D) -> Pose2D:
        return Pose2D(
            x=pose.x + random.uniform(-0.15, 0.15),
            y=pose.y + random.uniform(-0.15, 0.15),
            theta=pose.theta + random.uniform(-0.03, 0.03),
        )
