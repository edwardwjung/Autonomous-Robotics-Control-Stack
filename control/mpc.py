from __future__ import annotations

import math
from typing import List, Tuple

from common import Pose2D, Trajectory


class LightweightMPC:
    """Tiny MPC-like tracker using finite candidate controls."""

    def __init__(self) -> None:
        self.vel_candidates = [0.5, 1.0, 1.5]
        self.turn_candidates = [-0.6, -0.3, 0.0, 0.3, 0.6]

    def compute_control(self, pose: Pose2D, traj: Trajectory, horizon: int = 5, dt: float = 0.1) -> Tuple[float, float]:
        if not traj.waypoints:
            return 0.0, 0.0

        target = traj.waypoints[min(horizon, len(traj.waypoints) - 1)]
        best = (0.0, 0.0)
        best_cost = float("inf")

        for v in self.vel_candidates:
            for w in self.turn_candidates:
                x, y, th = pose.x, pose.y, pose.theta
                cost = 0.0
                for _ in range(horizon):
                    th += w * dt
                    x += v * math.cos(th) * dt
                    y += v * math.sin(th) * dt
                    cost += (x - target[0]) ** 2 + (y - target[1]) ** 2
                if cost < best_cost:
                    best_cost = cost
                    best = (v, w)

        return best
