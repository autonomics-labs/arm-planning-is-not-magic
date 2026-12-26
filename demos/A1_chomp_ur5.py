#!/usr/bin/env python3
"""
Appendix A1: CHOMP on the UR5, against the course's sampling pipeline.

Same scene, start and goal as demo 00. Four ways to get from the start to the goal:
  1. the straight line in joint space (no planning: it goes through the obstacles);
  2. the course's pipeline: RRT-Connect, then smooth_path (chapters 05-06);
  3. CHOMP (planners/chomp.py), starting from the straight line;
  4. both: RRT-Connect + smooth_path, then CHOMP starting from that path ("sample, then optimize").
Each path is checked by the course's collision checker every 0.01 rad, then timed by TOPP-RA (chapter 08).

Run:
    python demos/A1_chomp_ur5.py              # the table (a few seconds)
    python demos/A1_chomp_ur5.py --sweep 12   # reliability on 12 random solvable problems (about 5 minutes)
"""

import argparse
import importlib
import time

import numpy as np

from core.path_smoothing import smooth_path
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import ScratchPlanner, compute_path_length
from planners.chomp import ObstacleCost, chomp, densify, signed_distance

demo00 = importlib.import_module("demos.00_start_here")


def evaluate(name, path, seconds, checker, obstacles):
    """One row of the table: compute time, length, clearance, colliding samples, TOPP-RA duration."""
    dense = densify(path, 0.01)
    hits = sum(checker.in_collision(q) for q in dense)
    tenth = len(dense) // 10                            # the ends are fixed: judge the path away from them
    points = obstacles.body.locate(dense[tenth:len(dense) - tenth])[0]
    clearance = (signed_distance(points.reshape(-1, 3), checker.shapes)[0].reshape(points.shape[:2])
                 - obstacles.body.radius).min()                          # obstacles only, not the floor
    times, _ = ToppraTimeParameterizer(demo00.UR5_VEL_LIMITS, demo00.UR5_ACC_LIMITS).compute(list(path))
    print(f"{name:<36} {seconds:>7.2f} s {compute_path_length(list(path)):>8.2f} rad {clearance * 100:>+8.1f} cm "
          f"{hits:>5d} / {len(dense):<5d} {times[-1]:>8.2f} s")


def compare(robot, checker):
    space = JointStateSpace(robot)
    obstacles = ObstacleCost(checker)
    start, goal = demo00.Q_START, demo00.Q_GOAL

    t0 = time.perf_counter()
    raw = ScratchPlanner(space, "RRT-Connect", seed=1).plan(start, goal, timeout=20.0)
    smoothed = smooth_path(raw, collision_check=robot.in_collision, joint_limits=robot.joint_limits(),
                           rng=np.random.RandomState(0))  # smooth_path's shortcuts are random
    t_sampling = time.perf_counter() - t0
    from_line = chomp(checker, start, goal)
    polished = chomp(checker, start, goal, initial=smoothed)

    print(f"{'method':<36} {'compute':>9} {'length':>12} {'clearance':>11} {'colliding':>13} {'TOPP-RA':>10}")
    evaluate("straight line (no planning)", np.array([start, goal]), 0.0, checker, obstacles)
    evaluate("RRT-Connect + smooth_path (course)", np.array(smoothed), t_sampling, checker, obstacles)
    evaluate("CHOMP from the straight line", from_line.path, from_line.seconds, checker, obstacles)
    evaluate("RRT-Connect + smooth_path + CHOMP", polished.path, t_sampling + polished.seconds, checker, obstacles)
    print("\nclearance: the closest any capsule comes to an obstacle (negative: inside), over the middle 80 % of the")
    print("  path: the start pose itself is only 0.55 cm above the slab, and every path starts there;")
    print("colliding: samples, every 0.01 rad, where the course's checker (obstacles, floor, self) reports a hit.")


def budget(robot, checker, budgets=(600, 3000, 10000)):
    """Break it 4's follow-up: CHOMP from the sampled path, given more and more iterations."""
    start, goal = demo00.Q_START, demo00.Q_GOAL
    raw = ScratchPlanner(JointStateSpace(robot), "RRT-Connect", seed=1).plan(start, goal, timeout=20.0)
    seed = smooth_path(raw, collision_check=robot.in_collision, joint_limits=robot.joint_limits(),
                       rng=np.random.RandomState(0))
    print(f"CHOMP from the sampled path ({compute_path_length(list(seed)):.2f} rad), by iteration budget:")
    for iterations in budgets:
        result = chomp(checker, start, goal, initial=seed, iterations=iterations)
        print(f"{iterations:>6} iterations: {compute_path_length(list(result.path)):5.2f} rad, cost "
              f"{result.cost_history[-1]:.2f}, {result.seconds:5.1f} s, collision-free: {result.collision_free}", flush=True)
    line = chomp(checker, start, goal)
    print(f"from the straight line (600): {compute_path_length(list(line.path)):5.2f} rad, cost {line.cost_history[-1]:.2f}")


def solvable_pairs(n, robot, checker, seed=7):
    """``n`` random start/goal pairs that need planning and can be solved.

    Each end is a free random configuration, the straight line between them collides, and both ends can be
    reached from demo 00's start, so a path start -> home -> goal exists. About 4 in 10 free random UR5
    configurations sit in pockets of this scene that nothing can reach (the arm low and folded under the slab):
    a pair with such an end says nothing about either method, so it is skipped. Reachability is decided by
    RRT-Connect with a fixed iteration budget, which makes the pairs the same on every machine.
    """
    space = JointStateSpace(robot)
    rng = np.random.default_rng(seed)

    def free():
        while True:
            q = rng.uniform(-np.pi, np.pi, 6)
            if not checker.in_collision(q):
                return q

    def reachable(q):
        planner = ScratchPlanner(space, "RRT-Connect", seed=1, max_iters=20000)
        return planner.plan(demo00.Q_START, q, timeout=600.0) is not None

    pairs = []
    while len(pairs) < n:
        a, b = free(), free()
        if any(checker.in_collision(q) for q in densify(np.array([a, b]), 0.05)) and reachable(a) and reachable(b):
            pairs.append((a, b))
    return pairs


def sweep(n, robot, checker):
    """How often each method solves a random problem, and how long its paths are."""
    space = JointStateSpace(robot)
    print(f"Finding {n} solvable random problems (each end reachable from demo 00's start)...")
    rows = []
    for k, (a, b) in enumerate(solvable_pairs(n, robot, checker)):
        result = chomp(checker, a, b)
        t0 = time.perf_counter()
        sampled = ScratchPlanner(space, "RRT-Connect", seed=1).plan(a, b, timeout=20.0)
        if sampled is not None:
            sampled = smooth_path(sampled, collision_check=robot.in_collision, joint_limits=robot.joint_limits(),
                                  rng=np.random.RandomState(0))
        t_rrt = time.perf_counter() - t0
        polished = chomp(checker, a, b, initial=sampled) if sampled is not None else None
        rows.append((result.collision_free, result.seconds, length_if(result.collision_free, result.path),
                     sampled is not None, t_rrt, length_if(sampled is not None, sampled),
                     bool(polished and polished.collision_free), t_rrt + (polished.seconds if polished else 0.0),
                     length_if(polished and polished.collision_free, polished.path if polished else None)))
        r = rows[-1]
        print(f"problem {k + 1:2d}: CHOMP {verdict(r[0])} {r[2]:6.2f} rad | RRT-Connect + smooth_path {verdict(r[3])} "
              f"{r[5]:6.2f} rad | then CHOMP {verdict(r[6])} {r[8]:6.2f} rad", flush=True)
    rows = np.array(rows, dtype=float)
    print()
    for name, ok, seconds, length in [("CHOMP from the straight line", 0, 1, 2), ("RRT-Connect + smooth_path", 3, 4, 5),
                                      ("RRT-Connect + smooth_path + CHOMP", 6, 7, 8)]:
        print(f"{name:<34} {int(rows[:, ok].sum()):>2} / {n} solved, median {np.median(rows[:, seconds]):5.2f} s")
    for name, ok, length in [("CHOMP from the straight line", 0, 2), ("... + CHOMP", 6, 8)]:
        both = (rows[:, ok] == 1) & (rows[:, 3] == 1)
        if both.any():
            print(f"{name}: shorter than RRT-Connect + smooth_path in {int((rows[both, length] < rows[both, 5]).sum())} of "
                  f"{int(both.sum())} (median {np.median(rows[both, length]):.2f} vs {np.median(rows[both, 5]):.2f} rad)")


def length_if(ok, path):
    return compute_path_length(list(path)) if ok else np.nan


def verdict(ok):
    return "solved" if ok else "FAILED"


def main():
    parser = argparse.ArgumentParser(description="CHOMP on the UR5 vs RRT-Connect + smooth_path")
    parser.add_argument("--headless", action="store_true", help="accepted for CI; this demo never opens a viewer")
    parser.add_argument("--sweep", type=int, metavar="N", help="instead: reliability on N random solvable problems")
    parser.add_argument("--budget", action="store_true", help="instead: CHOMP from the sampled path with 600, 3000, 10000 iterations")
    args = parser.parse_args()

    print("=== Appendix A1: CHOMP on the UR5 (demo 00's scene) ===\n")
    robot = UR5RobotModel()
    checker = demo00.SCENE.apply_collision(robot)
    if args.budget:
        budget(robot, checker)
    elif args.sweep:
        sweep(args.sweep, robot, checker)
    else:
        compare(robot, checker)


if __name__ == "__main__":
    main()
