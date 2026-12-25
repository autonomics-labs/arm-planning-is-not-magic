#!/usr/bin/env python3
"""
Chapter 14: optimisation-based planning beyond CHOMP: STOMP and TrajOpt-lite, and which side of an obstacle they end on.

Run:
    python demos/14_optimization_planning.py              # demo 00: CHOMP, STOMP, TrajOpt-lite and the hybrid (about 20 s)
    python demos/14_optimization_planning.py --toy        # a disk on the straight line: which side does each end on?
    python demos/14_optimization_planning.py --windows    # a wall with two windows: does the seed's window hold?
    python demos/14_optimization_planning.py --sweep 12   # reliability on 12 random solvable problems (about 10 minutes)
"""

import argparse
import importlib
import time

import numpy as np
from scipy.optimize import least_squares

from core.collision_manager import Box
from core.path_smoothing import smooth_path
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import ScratchPlanner, compute_path_length
from planners.chomp import BodyPoints, ObstacleCost, chomp, hinge_cost
from planners.stomp import stomp, stomp_path
from planners.trajopt import trajopt
from visualization.scene import Scene, SceneObstacle

demo00 = importlib.import_module("demos.00_start_here")
a1 = importlib.import_module("demos.A1_chomp_ur5")

# ---------------------------------------------------------------------------------------------------------------------
# 1. Demo 00: the table
# ---------------------------------------------------------------------------------------------------------------------


def seed_path(robot, start, goal, seed):
    """Chapter 05-06's pipeline: RRT-Connect, then smooth_path. The seed of the hybrid, and of every 'seeds' test here."""
    raw = ScratchPlanner(JointStateSpace(robot), "RRT-Connect", seed=seed).plan(start, goal, timeout=20.0)
    return None if raw is None else np.array(smooth_path(raw, collision_check=robot.in_collision,
                                                         joint_limits=robot.joint_limits(), rng=np.random.RandomState(0)))


def plan_then_verify(checker, start, goal, seed):
    """The hybrid: seed with a sampled path, optimise it, and keep the optimised path only if the checker passes it.

    Returns ``(path, which)``, ``which`` being 'optimised' or 'seed' (the sampled path, which the checker already passed).
    """
    sampled = seed_path(checker.robot, start, goal, seed)
    result = trajopt(checker, start, goal, initial=sampled)
    return (result.path, "optimised") if result.collision_free else (sampled, "seed")


def compare(robot, checker):
    obstacles, (start, goal) = ObstacleCost(checker), (demo00.Q_START, demo00.Q_GOAL)
    print(f"{'method':<36} {'compute':>9} {'length':>12} {'clearance':>11} {'colliding':>13} {'TOPP-RA':>10}")
    a1.evaluate("straight line (no planning)", np.array([start, goal]), 0.0, checker, obstacles)
    for name, run in (("CHOMP from the straight line", lambda: chomp(checker, start, goal)),
                      ("STOMP from the straight line", lambda: stomp(checker, start, goal, seed=0)),
                      ("TrajOpt-lite from the straight line", lambda: trajopt(checker, start, goal))):
        result = run()
        a1.evaluate(name + ("" if result.collision_free else " (FAILED)"), result.path, result.seconds, checker, obstacles)
    t0 = time.perf_counter()
    sampled = seed_path(robot, start, goal, 1)
    t_seed = time.perf_counter() - t0
    a1.evaluate("RRT-Connect + smooth_path (the seed)", sampled, t_seed, checker, obstacles)
    for name, run in (("seed + CHOMP", lambda: chomp(checker, start, goal, initial=sampled)),
                      ("seed + TrajOpt-lite", lambda: trajopt(checker, start, goal, initial=sampled))):
        result = run()
        a1.evaluate(name + ("" if result.collision_free else " (FAILED)"), result.path, t_seed + result.seconds, checker, obstacles)
    path, which = plan_then_verify(checker, start, goal, 1)
    print(f"\nplan, optimise, verify: kept the {which} path ({compute_path_length(list(path)):.2f} rad)")


# ---------------------------------------------------------------------------------------------------------------------
# 2. A disk on the straight line: two sides, and the seed picks one
# ---------------------------------------------------------------------------------------------------------------------

TOY_START, TOY_GOAL = np.array([0.0, 0.0]), np.array([1.0, 0.0])
TOY_CENTRE, TOY_RADIUS, TOY_MARGIN, TOY_WAYPOINTS = np.array([0.5, 0.0]), 0.15, 0.05, 20


def toy_clearance(points):
    return np.linalg.norm(points - TOY_CENTRE, axis=-1) - TOY_RADIUS


def toy_seed(bulge):
    """The straight line with a sine bump of height ``bulge`` (above the disk if positive, below if negative)."""
    t = np.linspace(0.0, 1.0, TOY_WAYPOINTS)[:, None]
    return TOY_START + t * (TOY_GOAL - TOY_START) + np.array([0.0, bulge]) * np.sin(np.pi * t)


def _toy_smoothness():
    n = TOY_WAYPOINTS - 2
    K = (n + 1) * (np.eye(n + 1, n) - np.eye(n + 1, n, -1))
    e = np.zeros((n + 1, 2))
    e[0], e[-1] = -(n + 1) * TOY_START, (n + 1) * TOY_GOAL
    return n, K, e


def toy_chomp(seed, iterations=300, step=0.5, weight=10.0, max_move=0.02):
    """A 2-D CHOMP: covariant gradient steps on smoothness + weight * hinge(clearance)."""
    n, K, e = _toy_smoothness()
    inverse, x = np.linalg.inv(K.T @ K), seed[1:-1].copy()
    for _ in range(iterations):
        slope = hinge_cost(toy_clearance(x), TOY_MARGIN)[1]
        away = (x - TOY_CENTRE) / np.linalg.norm(x - TOY_CENTRE, axis=1)[:, None]
        update = step * inverse @ (K.T @ (K @ x + e) / (n + 1) ** 2 + weight * slope[:, None] * away)
        x = x - update * min(1.0, max_move / np.abs(update).max())
    return np.vstack([TOY_START, x, TOY_GOAL])


def toy_trajopt(seed, iterations=30, trust=0.1, penalty=10.0):
    """2-D TrajOpt-lite: linearise the clearance, solve for the step inside a trust region, grow the penalty."""
    n, K, e = _toy_smoothness()
    x, radius = seed[1:-1].copy(), trust
    def short(p):
        return np.maximum(TOY_MARGIN - toy_clearance(p), 0.0)
    def merit(p, mu):
        return 0.5 * np.sum((K @ p + e) ** 2) / (n + 1) + mu * np.sum(short(p) ** 2)
    for _ in range(iterations):
        away = (x - TOY_CENTRE) / np.linalg.norm(x - TOY_CENTRE, axis=1)[:, None]
        clearance, mu = toy_clearance(x), penalty

        def residual(dq):
            move = dq.reshape(n, 2)
            return np.concatenate([((K @ (x + move) + e) / np.sqrt(n + 1)).ravel(),
                                   np.sqrt(mu) * np.maximum(TOY_MARGIN - clearance - np.einsum("wj,wj->w", away, move), 0)])
        move = least_squares(residual, np.zeros(2 * n), bounds=(-radius, radius)).x.reshape(n, 2)
        if merit(x + move, mu) < merit(x, mu):
            x, radius = x + move, min(radius * 1.5, 0.3)
            penalty = min(penalty * 3, 1e4) if short(x).max() > 1e-3 else penalty
        else:
            radius *= 0.5
    return np.vstack([TOY_START, x, TOY_GOAL])


def toy_stomp(seed, noise_seed=0):
    def cost(points):
        return hinge_cost(toy_clearance(points), TOY_MARGIN)[0]
    return stomp_path(cost, TOY_START, TOY_GOAL, initial=seed, waypoints=TOY_WAYPOINTS, iterations=150, noise=0.05,
                      seed=noise_seed)[0]


TOY_METHODS = {"CHOMP": toy_chomp, "TrajOpt-lite": toy_trajopt, "STOMP": toy_stomp}
TOY_BULGES = (-0.3, -0.15, -0.05, 0.05, 0.15, 0.3)          # not 0: with no bulge the line is a saddle, a coin toss


def toy():
    print(f"{'seed bulge':>10} " + " ".join(f"{name:>22}" for name in TOY_METHODS))
    print(f"{'':>10} " + " ".join(f"{'middle height / clearance':>22}" for _ in TOY_METHODS))
    for bulge in TOY_BULGES:
        cells = []
        for method in TOY_METHODS.values():
            path = method(toy_seed(bulge))
            cells.append(f"{path[TOY_WAYPOINTS // 2, 1]:+8.2f} m / {toy_clearance(path).min() * 100:+6.1f} cm")
        print(f"{bulge:+10.2f} " + " ".join(f"{c:>22}" for c in cells))
    print("\nAbove the disk is +, below is -: every method ends on the side its seed bulged to.")


# ---------------------------------------------------------------------------------------------------------------------
# 3. A wall with two windows: the UR5's version of the same
# ---------------------------------------------------------------------------------------------------------------------

def _wall(z0, z1):
    return Box(np.array([0.32, 0.75, (z0 + z1) / 2]), np.array([0.04, 1.0, z1 - z0]))


# A wall across the swing from +X to +Y, 4 cm thick, open at its near end (y < 0.25), with gaps at z 0.2-0.5 (low
# window) and 0.7-1.0 (high window). Measured: the arm uses the low window or goes round the near end; never the high one.
WINDOWS = Scene(obstacles=[SceneObstacle(shape=_wall(z0, z1), color=(0.9, 0.2, 0.2, 0.75), label="wall")
                           for z0, z1 in ((-0.1, 0.2), (0.5, 0.7), (1.0, 1.6))])


WALL_X, WALL_Y0 = 0.32, 0.25          # the wall's plane, and the y where it starts (the near end is open)


def wall_crossing(bodies, path):
    """How far along the wall (y) the arm reaches where it passes the wall's plane.

    Below ``WALL_Y0`` the arm goes round the wall's near end. Above it, it goes through a window.
    """
    points = bodies.locate(path)[0]
    in_plane = np.abs(points[..., 0] - WALL_X) < 0.03
    return float(points[..., 1][in_plane].max()) if in_plane.any() else float("nan")


def windows(seeds):
    robot = UR5RobotModel()
    checker = WINDOWS.apply_collision(robot)
    bodies = BodyPoints(checker)
    start, goal = demo00.Q_START, demo00.Q_GOAL
    print(f"{'':>8} {'seed path':>20} {'CHOMP, 3000 it':>20} {'STOMP':>20} {'TrajOpt-lite':>20}   (length, y where the arm passes the wall: >0.25 = through a window)")
    def cell(path, ok=True):
        return f"{compute_path_length(list(path)):5.2f} rad {wall_crossing(bodies, path):4.2f} m{'' if ok else '!'}"
    for seed in range(1, seeds + 1):
        sampled = seed_path(robot, start, goal, seed)
        if sampled is None:
            continue
        results = [chomp(checker, start, goal, initial=sampled, iterations=3000),
                   stomp(checker, start, goal, initial=sampled, seed=0), trajopt(checker, start, goal, initial=sampled)]
        print(f"seed {seed:>3} {cell(sampled):>20} " + " ".join(f"{cell(r.path, r.collision_free):>20}" for r in results), flush=True)
    low = chomp(checker, start, goal, iterations=3000)
    print(f"\nfrom the straight line: CHOMP {cell(low.path, low.collision_free)}")
    print("Paths that end below 0.25 m go round the wall's near end; those above it go through the low window.")


# ---------------------------------------------------------------------------------------------------------------------
# 4. Random problems: how often does each work?
# ---------------------------------------------------------------------------------------------------------------------

def sweep(n, robot, checker):
    print(f"Finding {n} solvable random problems (each end reachable from demo 00's start)...")
    solved = {"CHOMP": [], "STOMP": [], "TrajOpt-lite": []}
    for k, (a, b) in enumerate(a1.solvable_pairs(n, robot, checker)):
        runs = {"CHOMP": chomp(checker, a, b), "STOMP": stomp(checker, a, b, seed=0), "TrajOpt-lite": trajopt(checker, a, b)}
        for name, r in runs.items():
            solved[name].append(r)
        print(f"problem {k + 1:2d}: " + " | ".join(f"{name} {compute_path_length(list(r.path)):6.2f} rad "
                                                    f"{'solved' if r.collision_free else 'FAILED'}" for name, r in runs.items()), flush=True)
    print()
    for name, runs in solved.items():
        print(f"{name:<14} {sum(r.collision_free for r in runs):>2} / {n} solved, median {np.median([r.seconds for r in runs]):.1f} s")


def main():
    parser = argparse.ArgumentParser(description="CHOMP, STOMP and TrajOpt-lite on the UR5, and which side they end on")
    parser.add_argument("--headless", action="store_true", help="accepted for CI; this demo never opens a viewer")
    parser.add_argument("--toy", action="store_true", help="instead: a disk on the straight line, in 2-D")
    parser.add_argument("--windows", type=int, nargs="?", const=8, metavar="SEEDS", help="instead: a wall with two windows")
    parser.add_argument("--sweep", type=int, metavar="N", help="instead: reliability on N random solvable problems")
    args = parser.parse_args()

    print("=== Chapter 14: optimisation-based planning beyond CHOMP ===\n")
    if args.toy:
        toy()
    elif args.windows:
        windows(args.windows)
    else:
        robot = UR5RobotModel()
        checker = demo00.SCENE.apply_collision(robot)
        sweep(args.sweep, robot, checker) if args.sweep else compare(robot, checker)


if __name__ == "__main__":
    main()
