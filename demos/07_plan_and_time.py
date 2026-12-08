#!/usr/bin/env python3
"""
Demo 07: the whole pipeline in one short script, from a planner's path to a timed trajectory.

    1. plan a path (seeded RRT, so every run prints the same numbers)
    2. smooth it: shortcut the zig-zag, then fit a curve checked against collisions and joint limits
    3. time it with TOPP-RA under velocity and acceleration limits

It times the raw path and the smoothed path the same way, so you can see what smoothing buys.
Try the flags (docs/07_path_vs_trajectory.md, "Break it"):

    python demos/07_plan_and_time.py
    python demos/07_plan_and_time.py --mode stop_at_waypoints   # full stop at every waypoint
    python demos/07_plan_and_time.py --shortcut-iterations 0    # skip the shortcut, fit the zig-zag
    python demos/07_plan_and_time.py --v-max 0.5                # half the speed limit: twice the time?
"""

import argparse

import numpy as np

from core.collision_manager import ShapeCollisionManager, Sphere
from core.path_smoothing import smooth_path
from core.robot_model import ROBOTS, robot_model
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import ScratchPlanner
from visualization.scene import Scene, SceneObstacle, scene_scale


def path_length(path):
    return float(sum(np.linalg.norm(b - a) for a, b in zip(path, path[1:])))


def main():
    parser = argparse.ArgumentParser(description="Plan, smooth and time-parameterize a 6-DOF path")
    parser.add_argument("--headless", action="store_true", help="accepted for CI; this demo never opens a window")
    parser.add_argument("--mode", choices=["smooth", "stop_at_waypoints"], default="smooth",
                        help="TOPP-RA mode: one smooth curve (default) or a full stop at every waypoint")
    parser.add_argument("--shortcut-iterations", type=int, default=100,
                        help="shortcut passes before the curve is fitted (0 = fit the raw zig-zag)")
    parser.add_argument("--v-max", type=float, default=1.0, help="velocity limit per joint [rad/s]")
    parser.add_argument("--robot", choices=list(ROBOTS), default="ur5",
                        help="which arm (default ur5); the sphere moves with its reach")
    args = parser.parse_args()

    # 1. An arm (the UR5 by default) that must reach around one sphere (the README's first example), and a seeded planner
    robot = robot_model(args.robot)
    q_start = np.array([0.0, -1.2, 1.2, -1.57, -1.57, 0.0])
    scene = Scene([SceneObstacle(Sphere(center=np.array([0.5, 0.42, 0.45]), radius=0.08))])
    # Computed from the arm's reach (exactly 1 for the UR5). Demo 00's bigger scene starts from the same factors and
    # moves its obstacles a little further when an arm's thick capsules need it (fit_scale there).
    scene = scene.scaled(scene_scale(robot, q_start))
    robot.set_collision_manager(ShapeCollisionManager(robot, scene.collision_shapes))
    state_space = JointStateSpace(robot)
    q_goal = np.array([1.2, -1.2, 1.2, -1.57, -1.57, 0.0])
    raw = ScratchPlanner(state_space, "RRT", seed=4).plan(q_start, q_goal, timeout=5.0)
    if raw is None:
        print("No path found!")
        return

    # 2. Smooth: shortcut + a curve re-checked against collisions and joint limits
    # Shortcutting picks random waypoint pairs: a seeded generator repeats the run. (RandomState(0) makes the picks
    # the chapters' numbers were measured with; np.random.default_rng(0) is the modern choice for new code.)
    curve = smooth_path(raw, collision_check=robot.in_collision, joint_limits=robot.joint_limits(),
                        shortcut_iterations=args.shortcut_iterations, rng=np.random.RandomState(0))

    # 3. Time both with TOPP-RA (v_max rad/s, 2 rad/s^2 per joint)
    toppra = ToppraTimeParameterizer(v_max=np.full(6, args.v_max), a_max=np.full(6, 2.0), mode=args.mode)
    print(f"TOPP-RA mode: {args.mode}, shortcut iterations: {args.shortcut_iterations}, "
          f"v_max: {args.v_max:g} rad/s, a_max: 2 rad/s^2\n")
    print(f"{'':12s} {'waypoints':>9s} {'length':>10s} {'duration':>10s}")
    for name, path in [("raw RRT", raw), ("smoothed", curve)]:
        t, q = toppra.compute(path)
        print(f"{name:12s} {len(path):9d} {path_length(path):6.2f} rad {t[-1]:8.2f} s")

    print(f"\nThe smoothed trajectory has {len(t)} samples; it starts at {np.round(q[0], 2)}")
    print(f"and ends at {np.round(q[-1], 2)}, both at rest.")


if __name__ == "__main__":
    main()
