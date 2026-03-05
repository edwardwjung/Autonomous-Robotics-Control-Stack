from __future__ import annotations

from common import Pose2D, RobotState


class SimpleStateEstimator:
    """Lightweight complementary-filter style estimator."""

    def __init__(self) -> None:
        self.alpha = 0.8

    def update(self, prior: RobotState, measured_pose: Pose2D, dt: float) -> RobotState:
        x = self.alpha * (prior.pose.x + prior.vx * dt) + (1 - self.alpha) * measured_pose.x
        y = self.alpha * (prior.pose.y + prior.vy * dt) + (1 - self.alpha) * measured_pose.y
        theta = self.alpha * prior.pose.theta + (1 - self.alpha) * measured_pose.theta

        vx = (x - prior.pose.x) / dt if dt > 0 else prior.vx
        vy = (y - prior.pose.y) / dt if dt > 0 else prior.vy
        return RobotState(pose=Pose2D(x=x, y=y, theta=theta), vx=vx, vy=vy)
