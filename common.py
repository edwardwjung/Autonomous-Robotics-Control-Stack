from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Tuple


Point = Tuple[float, float]
GridPoint = Tuple[int, int]


@dataclass
class Pose2D:
    x: float
    y: float
    theta: float = 0.0


@dataclass
class RobotState:
    pose: Pose2D
    vx: float = 0.0
    vy: float = 0.0


@dataclass
class OccupancyGrid:
    width: int
    height: int
    obstacles: List[GridPoint] = field(default_factory=list)

    def is_occupied(self, cell: GridPoint) -> bool:
        x, y = cell
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return True
        return cell in self.obstacles


@dataclass
class Detection:
    kind: str
    position: Point


@dataclass
class Trajectory:
    waypoints: List[Point]
