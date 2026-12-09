#!/usr/bin/env python3
"""
Demo 00 (start here): Collision-Aware Planning in the 3D viewer.

Plans a collision-free trajectory around three obstacles using RRT-Connect.
Obstacles are defined once in ``SCENE`` and shared between the collision manager
(so the planner avoids them) and the 3D viewer (so you can see them in the browser).

The arm sweeps 90° (base rotation) and must navigate around three obstacles
that block the direct joint-space path.

Run locally:
    python demos/00_start_here.py

The script prints the viewer's URL (http://localhost:8080) to open in your browser. The RGB axes on the tool
are its frame (x red, y green, z blue); the larger ones with a ring are the goal, and the panel shows how far the
tool is from it.

Or optionally inside Docker:
    docker run --rm -p 127.0.0.1:8080:8080 -e VISER_HOST=0.0.0.0 arm-planning-is-not-magic:ci \\
        python3 demos/00_start_here.py
"""

import argparse
import itertools
import os
import time

import numpy as np

from core.collision_manager import Box, ShapeCollisionManager, Sphere
from core.path_smoothing import smooth_path
from core.robot_model import ROBOTS, robot_model
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, ScratchPlanner
from visualization.scene import HeadlessVisualizer, Scene, SceneObstacle, scene_scale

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

# Another arm gets the same scene moved to its size: SCENE.scaled(fit_scale(robot)). The task must still hold:
CLEARANCE = 0.005   # start and goal at least 5 mm clear of every obstacle (tests/test_more_robots.py checks it too),
BLOCKED = 10        # and the direct move blocked at 10 or more of 101 samples along it, so the arm needs a detour.


def task_holds(robot, scene) -> bool:
    """Demo 00's task in ``scene``: start and goal ``CLEARANCE`` clear, and the straight move ``BLOCKED``."""
    padded = ShapeCollisionManager(robot, scene.collision_shapes, link_radii=robot.link_radii + CLEARANCE)
    if padded.in_collision(Q_START) or padded.in_collision(Q_GOAL):
        return False
    checker = ShapeCollisionManager(robot, scene.collision_shapes)
    straight = [checker.in_collision(Q_START + s * (Q_GOAL - Q_START)) for s in np.linspace(0, 1, 101)]
    return sum(straight) >= BLOCKED


def fit_scale(robot, step=0.02, reach=15):
    """The (x, y, z) factors that move SCENE onto ``robot`` and keep the task: ``scene_scale``'s, which follows the
    arm's reach and height (exactly 1 for the UR5), or the nearest one on a 2 % grid around it that holds. An arm
    whose capsules are thick for its size (the UR3e) needs its obstacles a little further out than its reach says."""
    xy, _, z = scene_scale(robot, Q_START)
    grid = sorted(itertools.product(range(-reach, reach + 1), repeat=2), key=lambda ij: (ij[0] ** 2 + ij[1] ** 2, ij))
    for i, j in grid:
        scale = (round(float(xy) * (1 + i * step), 3),) * 2 + (round(float(z) * (1 + j * step), 3),)
        if task_holds(robot, SCENE.scaled(scale)):
            return scale
    raise ValueError(f"no scale within {reach * step:.0%} of {robot.name}'s reach keeps demo 00's task")

def main():
    parser = argparse.ArgumentParser(description="Collision-aware planning in the 3D viewer")
    parser.add_argument("--headless", action="store_true", help="Skip browser server, sleeps, and wait loop")
    parser.add_argument("--robot", choices=list(ROBOTS), default="ur5",
                        help="which arm (default ur5); the scene is scaled to its reach, so it still needs a detour")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))

    if not headless:
        # Imported only when the browser view is wanted: viser takes a noticeable fraction of a second.
        from visualization.viser_visualizer import VISER_AVAILABLE, ViserVisualizer
        if not VISER_AVAILABLE:
            print('ERROR: pip install -e ".[viser]"')
            raise SystemExit(1)

    print("=== Demo 00 (start here): Collision-Aware Planning ===\n")

    robot = robot_model(args.robot)
    # The obstacles were placed around the UR5's tool; move them to the same place for another arm.
    scale = fit_scale(robot)
    scene = SCENE.scaled(scale)
    scene.apply_collision(robot)
    if args.robot != "ur5":                                  # the default output stays as it was
        print(f"Robot: {robot.name} (scene scaled by {scale})")
    fk = robot.kinematics
    state_space = JointStateSpace(robot)

    assert not robot.in_collision(Q_START), "BUG: start in collision"
    assert not robot.in_collision(Q_GOAL), "BUG: goal in collision"

    viz_cm = HeadlessVisualizer() if headless else ViserVisualizer(open_browser=False, fk=fk, urdf_path=str(robot.kinematics.urdf_path))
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
        viz.set_goal(fk.forward_kinematics(Q_GOAL))       # the goal's frame, and the tool's distance from it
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
        # TOPP-RA times a curve fitted near the path, not the path itself: check that curve too, and time the checked
        # polyline (stopping at each waypoint) if it clips anything.
        param = ToppraTimeParameterizer(v_max=UR5_VEL_LIMITS, a_max=UR5_ACC_LIMITS,
                                        collision_check=lambda q: not state_space.is_valid(q))
        time_stamps, trajectory = param.compute(path)
        if param.used_fallback:
            print("The timing curve clipped an obstacle, so the arm stops at each waypoint instead.")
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
