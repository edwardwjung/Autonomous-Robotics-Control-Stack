from __future__ import annotations

import argparse

from fleet_manager.manager import FleetManager
from simulation.runtime import AutonomousStackRuntime


def main() -> None:
    parser = argparse.ArgumentParser(description="Run autonomous robotics control stack demo")
    parser.add_argument("--planner", choices=["astar", "rrt"], default="astar")
    parser.add_argument("--steps", type=int, default=120)
    args = parser.parse_args()

    fleet = FleetManager()
    robot_id = "robot_001"
    fleet.register(robot_id)
    fleet.set_mission_state(robot_id, "navigating")

    runtime = AutonomousStackRuntime(planner=args.planner)
    logs = runtime.run(steps=args.steps)

    for row in logs[:: max(1, len(logs) // 10)]:
        x, y = row.pose
        print(
            f"t={row.t:03d} pose=({x:5.2f}, {y:5.2f}) detections={row.detections:02d} battery={row.battery:.3f}"
        )

    if logs:
        final_battery = logs[-1].battery
        fleet.tick(robot_id, 1.0 - final_battery)

    status = fleet.snapshot()[robot_id]
    print("\nMission summary")
    print(f"robot={status.robot_id} state={status.mission_state} battery={status.battery:.3f}")


if __name__ == "__main__":
    main()
