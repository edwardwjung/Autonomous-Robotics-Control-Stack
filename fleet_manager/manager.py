from __future__ import annotations

from dataclasses import dataclass
from typing import Dict


@dataclass
class RobotStatus:
    robot_id: str
    battery: float
    mission_state: str


class FleetManager:
    def __init__(self) -> None:
        self.robots: Dict[str, RobotStatus] = {}

    def register(self, robot_id: str) -> None:
        self.robots[robot_id] = RobotStatus(robot_id=robot_id, battery=1.0, mission_state="idle")

    def set_mission_state(self, robot_id: str, mission_state: str) -> None:
        status = self.robots[robot_id]
        status.mission_state = mission_state

    def tick(self, robot_id: str, energy_used: float) -> None:
        status = self.robots[robot_id]
        status.battery = max(0.0, status.battery - energy_used)

    def snapshot(self) -> Dict[str, RobotStatus]:
        return dict(self.robots)
