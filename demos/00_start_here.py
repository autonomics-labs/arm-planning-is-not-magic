#!/usr/bin/env python3
"""
Demo 00 (start here): Meshcat Collision-Aware Planning.

Plans a collision-free trajectory around three obstacles using RRT-Connect.
Obstacles are defined once in ``SCENE`` and shared between the collision manager
(so the planner avoids them) and Meshcat (so you can see them in the browser).

The arm sweeps 90° (base rotation) and must navigate around three obstacles
that block the direct joint-space path.

Run locally:
    python demos/00_start_here.py

The script prints the Meshcat viewer URL to open in your browser.

Or optionally inside Docker:
    docker run --rm -p 7000:7000 arm-planning-is-not-magic:ci \\
        python3 demos/00_start_here.py
"""

import argparse
import os
import time

import numpy as np

from core.collision_manager import Box, Sphere
from core.path_smoothing import smooth_path
from core.robot_model import ROBOTS, robot_model
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, ScratchPlanner
from visualization.scene import HeadlessVisualizer, Scene, SceneObstacle

UR5_VEL_LIMITS = np.array([2.0, 2.0, 2.0, 2.0, 2.0, 2.0])
UR5_ACC_LIMITS = np.array([1.5, 1.5, 1.5, 1.5, 1.5, 1.5])

# Arm pointing forward (+X)
Q_START = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
# Arm pointing left (+Y), 90° base rotation — must navigate around obstacles
Q_GOAL = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])

SCENE = Scene(
    obstacles=[
        SceneObstacle(
            shape=Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])),
            color=(0.9, 0.2, 0.2, 0.75),
            label="diagonal slab",
        ),
        SceneObstacle(
            shape=Box(np.array([0.15, 0.38, 0.38]), np.array([0.06, 0.08, 0.55])),
            color=(0.9, 0.6, 0.1, 0.75),
            label="side pillar",
        ),
        SceneObstacle(
            shape=Sphere(np.array([0.3, 0.3, 0.42]), 0.07),
            color=(0.2, 0.7, 0.9, 0.75),
            label="upper sphere",
        ),
    ],
)

# How far to move SCENE for each arm (x, y, z factors about the base), so that start and goal stay at least 5 mm clear
# and the direct move is still blocked (tests/test_more_robots.py checks both). For this demo the table overrides
# visualization.scene.scene_scale, which the other demos use: the UR10e's entry is what scene_scale computes (the UR5
# scaled to its reach and height), but the UR3e needs its obstacles a little further out, because its capsules are
# thick for its size (they enclose Universal Robots' coarse collision meshes).
SCENE_SCALE = {"ur5": (1.0, 1.0, 1.0), "ur3e": (0.816, 0.816, 0.667), "ur10e": (1.428, 1.428, 1.567)}


def main():
    parser = argparse.ArgumentParser(description="Meshcat collision-aware planning demo")
    parser.add_argument("--headless", action="store_true", help="Skip browser server, sleeps, and wait loop")
    parser.add_argument("--robot", choices=list(ROBOTS), default="ur5",
                        help="which arm (default ur5); the scene is scaled to its reach, so it still needs a detour")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))

    if not headless:
        # Imported only when the browser view is wanted: meshcat takes a noticeable fraction of a second.
        try:
            from visualization.meshcat_visualizer import MeshcatVisualizer
        except ImportError:
            print("ERROR: pip install meshcat")
            raise SystemExit(1)

    print("=== Demo 00 (start here): Meshcat Collision-Aware Planning ===\n")

    robot = robot_model(args.robot)
    # The obstacles were placed around the UR5's tool; move them to the same place for another arm.
    scene = SCENE.scaled(SCENE_SCALE[args.robot])
    scene.apply_collision(robot)
    if args.robot != "ur5":                                  # the default output stays as it was
        print(f"Robot: {robot.name} (scene scaled by {SCENE_SCALE[args.robot]})")
    fk = robot.kinematics
    state_space = JointStateSpace(robot)

    assert not robot.in_collision(Q_START), "BUG: start in collision"
    assert not robot.in_collision(Q_GOAL), "BUG: goal in collision"

    viz_cm = HeadlessVisualizer() if headless else MeshcatVisualizer(open_browser=False, fk=fk, urdf_path=str(robot.kinematics.urdf_path))
    with viz_cm as viz:
        print()
        print(f"==> Open in browser: {viz.url}")
        if not headless:
            print("    Waiting 6s before continuing...")
            time.sleep(6)

        print("Adding obstacles to scene...")
        scene.draw(viz)
        for obs in scene.obstacles:
            print(f"  [{obs.label}]")

        start_ee = fk.forward_kinematics(Q_START)[:3, 3]
        goal_ee = fk.forward_kinematics(Q_GOAL)[:3, 3]
        print(f"\nStart EE: {np.round(start_ee, 3)}")
        print(f"Goal  EE: {np.round(goal_ee, 3)}")
        viz.visualize_configuration(Q_START)
        viz.add_marker(tuple(start_ee), color=(0.0, 1.0, 1.0), size=0.03)
        viz.add_marker(tuple(goal_ee), color=(1.0, 1.0, 0.0), size=0.03)
        if not headless:
            time.sleep(3)

        print("\nPlanning with RRT-Connect (timeout 20s)...")
        t0 = time.time()
        if OMPL_AVAILABLE:
            from planners import OMPLPlanner

            planner = OMPLPlanner(state_space, "RRT-Connect", seed=1)
        else:
            planner = ScratchPlanner(state_space, "RRT-Connect", seed=1)
        result = planner.plan(Q_START, Q_GOAL, timeout=20.0)
        print(f"Planning took {time.time() - t0:.2f}s")

        if result is None:
            print("Planning failed.")
            if not headless:
                time.sleep(60)
            return

        print(f"Raw path: {len(result)} waypoints")
        path = smooth_path(
            result,
            collision_check=robot.in_collision,
            shortcut_iterations=150,
            joint_limits=robot.joint_limits(),
        )
        print(f"Smoothed: {len(path)} waypoints")

        viz.visualize_path(
            path,
            color=(1.0, 0.7, 0.0),
            show_waypoints=True,
            waypoint_color=(1.0, 0.4, 0.0),
            waypoint_size=0.012,
        )
        if not headless:
            print("Path shown in orange. Waiting 4s before executing...")
            time.sleep(4)

        print("Parameterizing...")
        param = ToppraTimeParameterizer(v_max=UR5_VEL_LIMITS, a_max=UR5_ACC_LIMITS)
        time_stamps, trajectory = param.compute(path)
        print(f"Trajectory: {len(trajectory)} pts, {time_stamps[-1]:.2f}s")

        print("\nExecuting — watch the arm navigate around obstacles...")
        viz.visualize_trajectory(
            trajectory,
            time_stamps=time_stamps,
            real_time=not headless,
            speed=0.75,
            show_ee_trail=True,
        )

        if not headless:
            print("\nDone. Server alive — Ctrl+C to stop.")
            while True:
                time.sleep(5)


if __name__ == "__main__":
    main()
