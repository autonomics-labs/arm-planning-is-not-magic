#!/usr/bin/env python3
"""
Chapter 15: why production planners are so much faster.

Every number in docs/15_production_speed.md is printed here, on demo 00's UR5 and scene:
  1. one collision check, one configuration at a time vs a batch of B in one NumPy call;
  2. one edge: samples checked one by one (bisection order) vs the whole edge in a batch, by edge length;
  3. a whole RRT-Connect plan, scalar edge checks vs batched ones (same paths);
  4. the sphere model: k spheres per capsule, cost and how often it calls a colliding configuration free;
  5. the price: plan with the thin-sphere model, then ask the capsule model whether each path is valid.

Run:
    python demos/15_production_speed.py            # everything (about 1 minute)
    python demos/15_production_speed.py --quick    # fewer configurations and seeds (a few seconds)
"""

import argparse
import importlib
import time

import numpy as np

from core.robot_model import UR5RobotModel
from core.sphere_model import sphere_in_collision_batch
from core.state_space import JointStateSpace
from planners import ScratchPlanner
from planners.scratch import _edge_free

demo00 = importlib.import_module("demos.00_start_here")

BATCH_SIZES = (1, 10, 100, 1000)
EDGE_SAMPLES = (5, 10, 25, 50)
SPHERES = (1, 2, 4, 6)
EDGE_STEP = 0.1          # the planners' default: samples along an edge are 0.1 rad apart
RECHECK_STEP = 0.02      # how finely a finished path is re-checked: finer than the planner's edge_step


def best_of(function, repeats=3):
    """Smallest wall-clock time [s] of ``repeats`` calls: the least disturbed one."""
    times = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        function()
        times.append(time.perf_counter() - t0)
    return min(times)


def random_configs(robot, n, seed=0):
    return np.random.default_rng(seed).uniform(*robot.joint_limits(), (n, robot.dof()))


def per_check_cost(robot, manager, n):
    """Scalar microseconds per check, and the batch cost per configuration for each batch size; they must agree."""
    Q = random_configs(robot, n)
    scalar = best_of(lambda: [manager.in_collision(q) for q in Q[:min(n, 2000)]]) / min(n, 2000) * 1e6
    expected = np.array([manager.in_collision(q) for q in Q])
    assert (manager.in_collision_batch(Q) == expected).all(), "the batch checker disagrees with the scalar one"
    rows = []
    for b in BATCH_SIZES:
        reps = max(1, n // b)
        t = best_of(lambda: [manager.in_collision_batch(Q[:b]) for _ in range(reps)]) / (reps * b) * 1e6
        rows.append((b, t))
    return scalar, rows, float(expected.mean())


def free_edges(space, n_samples, count=20, seed=1):
    """``count`` free edges of exactly ``n_samples`` samples: straight rays from demo 00's start, cut where they hit."""
    rng = np.random.default_rng(seed)
    directions = rng.normal(size=(400, space.dim))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    # A hair under EDGE_STEP, so that discretize() cuts the edge into exactly n_samples - 1 steps, not one more.
    steps = EDGE_STEP * (1 - 1e-9) * np.arange(n_samples)
    ray = demo00.Q_START + directions[:, None, :] * steps[None, :, None]
    free = ~space.robot._collision_manager.in_collision_batch(ray.reshape(-1, space.dim)).reshape(400, n_samples)
    return [(demo00.Q_START, r[-1]) for r, ok in zip(ray, free.all(axis=1)) if ok][:count]


def edge_cost(space):
    """Microseconds per free edge, one sample at a time vs batched, for each edge length (in samples)."""
    rows = []
    for n in EDGE_SAMPLES:
        edges = free_edges(space, n)
        if len(edges) < 3:
            continue
        times = []
        for batched in (False, True):
            space.batch_edges = batched
            times.append(best_of(lambda: [_edge_free(space, a, b, EDGE_STEP, {"collision_checks": 0})
                                          for a, b in edges]) / len(edges) * 1e6)
        space.batch_edges = False
        rows.append((n, len(edges), *times))
    return rows


def plan_cost(space, seeds):
    """Median RRT-Connect wall time [ms] with scalar and batched edge checks, and whether the paths are identical."""
    medians, same = [], True
    paths = {}
    for batched in (False, True):
        space.batch_edges = batched
        times = []
        for seed in seeds:
            t0 = time.perf_counter()
            paths[batched, seed] = ScratchPlanner(space, "RRT-Connect", seed=seed).plan(
                demo00.Q_START, demo00.Q_GOAL, timeout=20.0)
            times.append(time.perf_counter() - t0)
        medians.append(float(np.median(times)) * 1e3)
    space.batch_edges = False
    for seed in seeds:
        a, b = paths[False, seed], paths[True, seed]
        same &= (a is None and b is None) or (a is not None and b is not None and np.array_equal(a, b))
    return medians, same


def sphere_cost(robot, manager, n):
    """Per sphere count: microseconds per configuration, agreement with the capsules, collisions it calls free."""
    Q = random_configs(robot, n)
    capsule = manager.in_collision_batch(Q)
    rows = []
    for k in SPHERES:
        hit = np.concatenate([sphere_in_collision_batch(manager, Q[i:i + 500], k) for i in range(0, n, 500)])
        t = best_of(lambda: sphere_in_collision_batch(manager, Q[:min(n, 1000)], k)) / min(n, 1000) * 1e6
        rows.append((k, t, float((hit == capsule).mean()), int((capsule & ~hit).sum()), int((hit & ~capsule).sum())))
    return rows


class SphereSpace(JointStateSpace):
    """A state space that judges validity with k spheres per capsule instead of capsules."""

    def __init__(self, robot, k):
        super().__init__(robot)
        self.k = k

    def is_valid(self, q):
        return bool(self.within_limits(q)) and not sphere_in_collision_batch(
            self.robot._collision_manager, np.asarray(q)[None], self.k)[0]


def path_is_valid(manager, path):
    """True when the capsule model finds every sample of the path, every RECHECK_STEP rad, free."""
    for a, b in zip(path[:-1], path[1:]):
        steps = max(1, int(np.ceil(np.linalg.norm(b - a) / RECHECK_STEP)))
        samples = a + np.linspace(0.0, 1.0, steps + 1)[:, None] * (b - a)
        if manager.in_collision_batch(samples).any():
            return False
    return True


def path_validity(robot, manager, seeds):
    """Plan with k spheres (and with capsules), re-check with capsules: how many of the paths are valid."""
    rows = []
    for name, k in [(f"{k} sphere{'s' if k > 1 else ''} per capsule", k) for k in SPHERES[:3]] + [("capsules", None)]:
        space = JointStateSpace(robot) if k is None else SphereSpace(robot, k)
        paths = [ScratchPlanner(space, "RRT-Connect", seed=s).plan(demo00.Q_START, demo00.Q_GOAL, timeout=20.0)
                 for s in seeds]
        solved = [p for p in paths if p is not None]
        rows.append((name, len(solved), sum(path_is_valid(manager, np.array(p)) for p in solved)))
    return rows


def main():
    parser = argparse.ArgumentParser(description="Why production planners are so much faster (chapter 15)")
    parser.add_argument("--headless", action="store_true", help="accepted for CI; this demo never opens a viewer")
    parser.add_argument("--quick", action="store_true", help="fewer configurations and seeds, for a smoke test")
    args = parser.parse_args()
    n, plan_seeds, valid_seeds = (500, range(1, 4), range(1, 6)) if args.quick else (5000, range(1, 21), range(1, 101))

    print("=== Chapter 15: why production planners are so much faster (demo 00's UR5 and scene) ===\n")
    robot = UR5RobotModel()
    manager = demo00.SCENE.apply_collision(robot)
    space = JointStateSpace(robot)

    scalar, rows, rate = per_check_cost(robot, manager, n)
    print(f"1. One check, {n} uniform random configurations ({rate:.0%} collide); batch == scalar on every one")
    print(f"   scalar in_collision          {scalar:7.1f} us per check")
    for b, t in rows:
        print(f"   batch of {b:<5d}                {t:7.2f} us per configuration  ({scalar / t:4.1f}x)")

    print("\n2. One free edge (nothing blocks it, so no early exit helps), edge_step 0.1 rad")
    print("   samples   one by one    batched   speedup")
    for samples, count, one_by_one, batched in edge_cost(space):
        print(f"   {samples:>7d} {one_by_one:9.0f} us {batched:8.0f} us   {one_by_one / batched:4.1f}x   ({count} edges)")

    (scalar_ms, batch_ms), same = plan_cost(space, plan_seeds)
    print(f"\n3. RRT-Connect on demo 00, median of {len(plan_seeds)} seeds: {scalar_ms:.1f} ms with scalar edge "
          f"checks, {batch_ms:.1f} ms batched; identical paths: {same}")

    print(f"\n4. Sphere model, {n} random configurations (capsule checker, batched: "
          f"{rows[-1][1]:.2f} us per configuration)")
    print("   spheres   us per config   agrees with capsules   collisions called free   free called colliding")
    for k, t, agree, missed, invented in sphere_cost(robot, manager, n):
        print(f"   {k:>7d} {t:13.2f} {agree:20.1%} {missed:24d} {invented:23d}")

    print(f"\n5. Plan with a model, then re-check each path with the capsules every {RECHECK_STEP} rad "
          f"(seeds {valid_seeds[0]}-{valid_seeds[-1]})")
    for name, solved, valid in path_validity(robot, manager, valid_seeds):
        print(f"   planned with {name:<24} solved {solved:>3d}, valid under the capsule checker {valid:>3d}")


if __name__ == "__main__":
    main()
