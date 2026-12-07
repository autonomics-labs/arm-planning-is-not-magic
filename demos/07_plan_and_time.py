#!/usr/bin/env python3
"""
Demo 01: Plan and time-parameterize a joint-space path for a 6DOF robot.

This demo shows the full pipeline (no visualization):
1. Define robot model
2. Define state space and collision manager
3. Plan a path using OMPL RRT
4. Time-parameterize path using TOPP-RA
5. Print summary statistics
"""

import argparse
import os

import numpy as np

from core.collision_manager import NullCollisionManager
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, ScratchPlanner


def main():
    parser = argparse.ArgumentParser(description="Plan and time-parameterize a 6-DOF path")
    parser.add_argument("--headless", action="store_true", help="Run non-interactively")
    args = parser.parse_args()
    _ = args.headless or bool(os.environ.get("HEADLESS"))

    # ---------------------------
    # 1. Define robot
    # ---------------------------
    robot = UR5RobotModel()  # or any 6DOF industrial robot

    # ---------------------------
    # 2. State space and collision manager
    # ---------------------------
    collision_manager = NullCollisionManager()
    robot.set_collision_manager(collision_manager)
    state_space = JointStateSpace(robot)

    # ---------------------------
    # 3. Plan path using OMPL RRT
    # ---------------------------
    dof = robot.dof()
    q_start = np.array([0.0, 0.927747217, 0.0, 0.642, 0.0, 0.0])
    q_goal = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])

    if OMPL_AVAILABLE:
        from planners import OMPLPlanner

        planner = OMPLPlanner(state_space, "RRT", step_size=0.1)
    else:
        planner = ScratchPlanner(state_space, "RRT", seed=1)
    path = planner.plan(q_start, q_goal, timeout=2.0)

    if path is None:
        print("No path found!")
        return

    print(f"Planned path with {len(path)} waypoints.")

    # ---------------------------
    # 4. Time-parameterize using TOPP-RA
    # ---------------------------
    v_max = np.ones(dof) * 1.0  # rad/s
    a_max = np.ones(dof) * 2.0  # rad/s^2

    toppra = ToppraTimeParameterizer(v_max, a_max)
    time_stamps, trajectory = toppra.compute(path)

    # ---------------------------
    # 5. Print summary statistics
    # ---------------------------
    print(f"Trajectory duration: {time_stamps[-1]:.3f} s")
    print(f"Number of samples: {trajectory.shape[0]}")
    print(f"Sampled trajectory shape: {trajectory.shape}")
    print(f"First waypoint: {trajectory[0]}")
    print(f"Last waypoint:  {trajectory[-1]}")


if __name__ == "__main__":
    main()
