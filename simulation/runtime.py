from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from common import Pose2D, RobotState, Trajectory
from control.mpc import LightweightMPC
from control.pid import PIDController, PIDGains
from perception.object_detection import RuleBasedObjectDetector
from perception.slam import SimpleSLAM
from planning.astar import AStarPlanner
from planning.rrt import RRTPlanner
from state_estimation.ekf import SimpleStateEstimator

from .world import SimWorld


@dataclass
class StepLog:
    t: int
    pose: Tuple[float, float]
    detections: int
    battery: float


class AutonomousStackRuntime:
    def __init__(self, planner: str = "astar") -> None:
        self.world = SimWorld()
        self.slam = SimpleSLAM(width=self.world.width, height=self.world.height)
        self.detector = RuleBasedObjectDetector()
        self.estimator = SimpleStateEstimator()
        self.mpc = LightweightMPC()
        self.speed_pid = PIDController(PIDGains(kp=0.8, ki=0.05, kd=0.1))
        self.astar = AStarPlanner()
        self.rrt = RRTPlanner()
        self.planner = planner

    def _plan(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[Trajectory]:
        if self.planner == "rrt":
            return self.rrt.plan(self.slam.grid, (float(start[0]), float(start[1])), (float(goal[0]), float(goal[1])))
        return self.astar.plan(self.slam.grid, start, goal)

    def run(self, steps: int = 120, dt: float = 0.1) -> List[StepLog]:
        state = RobotState(pose=Pose2D(1.0, 1.0, 0.0))
        goal = (self.world.width - 2, self.world.height - 2)
        battery = 1.0
        logs: List[StepLog] = []

        for t in range(steps):
            raw = self.world.lidar_scan(state.pose)
            lidar_hits = [(x, y) for x, y, _ in raw]

            self.slam.update(state.pose, lidar_hits)
            detections = self.detector.detect(raw)
            measured_pose = self.world.noisy_pose_measurement(state.pose)
            state = self.estimator.update(state, measured_pose, dt)

            start_cell = (int(round(state.pose.x)), int(round(state.pose.y)))
            traj = self._plan(start_cell, goal)
            if traj is None or not traj.waypoints:
                logs.append(StepLog(t=t, pose=(state.pose.x, state.pose.y), detections=len(detections), battery=battery))
                continue

            desired_speed = 1.0
            speed_cmd = self.speed_pid.step(desired_speed - math.hypot(state.vx, state.vy), dt)
            v_ff, w_cmd = self.mpc.compute_control(state.pose, traj, horizon=4, dt=dt)
            v_cmd = max(0.0, min(2.0, v_ff + speed_cmd))

            state.pose.theta += w_cmd * dt
            state.pose.x += v_cmd * math.cos(state.pose.theta) * dt
            state.pose.y += v_cmd * math.sin(state.pose.theta) * dt

            battery = max(0.0, battery - 0.0008 * (v_cmd + abs(w_cmd)))
            logs.append(StepLog(t=t, pose=(state.pose.x, state.pose.y), detections=len(detections), battery=battery))

            if (state.pose.x - goal[0]) ** 2 + (state.pose.y - goal[1]) ** 2 < 1.0:
                break

        return logs
