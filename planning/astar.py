from __future__ import annotations

import heapq
from typing import Dict, List, Optional, Tuple

from common import GridPoint, OccupancyGrid, Trajectory


class AStarPlanner:
    def _heuristic(self, a: GridPoint, b: GridPoint) -> float:
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def _neighbors(self, node: GridPoint) -> List[GridPoint]:
        x, y = node
        return [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]

    def plan(self, grid: OccupancyGrid, start: GridPoint, goal: GridPoint) -> Optional[Trajectory]:
        frontier: List[Tuple[float, GridPoint]] = []
        heapq.heappush(frontier, (0.0, start))

        came_from: Dict[GridPoint, Optional[GridPoint]] = {start: None}
        cost_so_far: Dict[GridPoint, float] = {start: 0.0}

        while frontier:
            _, current = heapq.heappop(frontier)
            if current == goal:
                break

            for nxt in self._neighbors(current):
                if grid.is_occupied(nxt):
                    continue
                new_cost = cost_so_far[current] + 1.0
                if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                    cost_so_far[nxt] = new_cost
                    priority = new_cost + self._heuristic(nxt, goal)
                    heapq.heappush(frontier, (priority, nxt))
                    came_from[nxt] = current

        if goal not in came_from:
            return None

        path: List[GridPoint] = []
        node: Optional[GridPoint] = goal
        while node is not None:
            path.append(node)
            node = came_from[node]
        path.reverse()

        return Trajectory(waypoints=[(float(x), float(y)) for x, y in path])
