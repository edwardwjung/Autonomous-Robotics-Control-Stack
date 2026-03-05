from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import List, Optional

from common import OccupancyGrid, Point, Trajectory


@dataclass
class _Node:
    point: Point
    parent: int


class RRTPlanner:
    def __init__(self, step_size: float = 1.0, max_iter: int = 1000) -> None:
        self.step_size = step_size
        self.max_iter = max_iter

    def _dist(self, a: Point, b: Point) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _nearest(self, nodes: List[_Node], p: Point) -> int:
        return min(range(len(nodes)), key=lambda i: self._dist(nodes[i].point, p))

    def _steer(self, src: Point, dst: Point) -> Point:
        d = self._dist(src, dst)
        if d <= self.step_size:
            return dst
        ux = (dst[0] - src[0]) / d
        uy = (dst[1] - src[1]) / d
        return (src[0] + ux * self.step_size, src[1] + uy * self.step_size)

    def _free(self, grid: OccupancyGrid, p: Point) -> bool:
        return not grid.is_occupied((int(round(p[0])), int(round(p[1]))))

    def plan(self, grid: OccupancyGrid, start: Point, goal: Point) -> Optional[Trajectory]:
        nodes = [_Node(point=start, parent=-1)]

        for _ in range(self.max_iter):
            sample = goal if random.random() < 0.1 else (
                random.uniform(0, grid.width - 1),
                random.uniform(0, grid.height - 1),
            )
            near_idx = self._nearest(nodes, sample)
            new_point = self._steer(nodes[near_idx].point, sample)

            if not self._free(grid, new_point):
                continue

            nodes.append(_Node(point=new_point, parent=near_idx))
            new_idx = len(nodes) - 1

            if self._dist(new_point, goal) < self.step_size:
                nodes.append(_Node(point=goal, parent=new_idx))
                return self._build_path(nodes)

        return None

    def _build_path(self, nodes: List[_Node]) -> Trajectory:
        path: List[Point] = []
        idx = len(nodes) - 1
        while idx >= 0:
            node = nodes[idx]
            path.append(node.point)
            idx = node.parent
        path.reverse()
        return Trajectory(waypoints=path)
