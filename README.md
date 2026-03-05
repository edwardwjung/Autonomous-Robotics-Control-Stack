# Autonomous Robotics Control Stack

This project demonstrates a full autonomy loop for ground robotics, from perception to control, in a deterministic simulation runtime.

## Highlights
- Built subsystem boundaries for perception, estimation, planning, control, simulation, and fleet state.
- Implemented runnable planners/controllers and wired them into a closed-loop execution path.
- Structured the codebase so each subsystem can be swapped independently.
- End-to-end autonomy loop: perception -> estimation -> planning -> control -> actuation.
- Planner diversity: A* for deterministic grid planning and RRT for sampling-based behavior.
- Control strategy combines stabilization and predictive tracking concepts.
- Deterministic simulation loop supports repeatable testing and iteration.
- Module-first architecture mirrors real robotics software ownership.
