from __future__ import annotations

from typing import Iterable, List, Tuple

from common import GridPoint, OccupancyGrid, Pose2D


class SimpleSLAM:
    """Toy occupancy-grid SLAM update from range hits."""

    def __init__(self, width: int, height: int) -> None:
        self.grid = OccupancyGrid(width=width, height=height)

    def update(self, pose: Pose2D, lidar_hits: Iterable[Tuple[float, float]]) -> OccupancyGrid:
        new_obstacles: List[GridPoint] = []
        for hx, hy in lidar_hits:
            gx, gy = int(round(hx)), int(round(hy))
            cell = (gx, gy)
            if 0 <= gx < self.grid.width and 0 <= gy < self.grid.height:
                new_obstacles.append(cell)
        if new_obstacles:
            merged = set(self.grid.obstacles)
            merged.update(new_obstacles)
            self.grid.obstacles = sorted(merged)
        return self.grid
