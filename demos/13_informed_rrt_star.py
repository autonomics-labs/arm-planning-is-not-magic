#!/usr/bin/env python3
"""
Demo 13: RRT* that keeps improving (Informed RRT*), against chapter 05's rrt_star.

Same scene, start and goal as demo 00. Three runs per seed, from the same random numbers, so each starts with the
same first path:
  1. rrt_star as chapter 05 ships it: it stops 50 iterations after its first path;
  2. the same loop, kept going, with uniform samples;
  3. the same loop, kept going, sampling only inside the ellipsoid that can hold a shorter path (Informed RRT*).
The only difference between 2 and 3 is where the samples go. Effort is counted in collision checks, not seconds,
so the numbers are the same on every machine.

Run:
    python demos/13_informed_rrt_star.py                   # seed 1, one turn per joint, a few seconds
    python demos/13_informed_rrt_star.py --ompl            # adds OMPL's Informed RRT* and BIT* (their budget is time)
    python demos/13_informed_rrt_star.py --full --seeds 3  # demo 00's own box: about 5 minutes
    python demos/13_informed_rrt_star.py --plot curves.png --seeds 5
"""

import argparse
import importlib
import time

import numpy as np

from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import (
    OMPL_AVAILABLE,
    compute_path_length,
    ellipsoid_volume_ratio,
    informed_rrt_star,
    rrt_star,
)

demo00 = importlib.import_module("demos.00_start_here")
UR5OneTurn = importlib.import_module("demos.05_compare_planners").UR5OneTurn  # joints limited to -pi..pi

BUDGETS = (5_000, 10_000, 15_000)  # collision checks
VARIANTS = ("rrt_star as shipped", "kept going, uniform", "informed")
STRAIGHT_LINE = float(np.linalg.norm(demo00.Q_GOAL - demo00.Q_START))  # blocked, so only a lower bound
SHORTEST_FOUND = 1.86  # rad: docs/05's "How far from optimal?" box


def make_space(full):
    """Demo 00's scene and limits (``full``), or the same scene with every joint limited to one turn."""
    robot = (UR5RobotModel if full else UR5OneTurn)(collision_manager=None)
    demo00.SCENE.apply_collision(robot)
    return JointStateSpace(robot)


def run(space, variant, seed, max_iters):
    """One run of ``variant``: ``(path, curve)`` where curve is ``[(collision_checks, cost), ...]``, best so far."""
    q_s, q_g = demo00.Q_START, demo00.Q_GOAL
    if variant == VARIANTS[0]:
        path, stats = rrt_star(space, q_s, q_g, seed=seed, max_iters=max_iters, timeout=1e9)
        curve = [(stats["collision_checks"], compute_path_length(path))] if path is not None else []
    else:
        path, stats = informed_rrt_star(
            space, q_s, q_g, seed=seed, max_iters=max_iters, timeout=1e9, informed=variant == VARIANTS[2]
        )
        curve = [(checks, cost) for _, _, checks, cost in stats["history"]]
    return path, curve


def cost_at(curve, checks):
    """The best cost found within ``checks`` collision checks (nan if no path yet)."""
    costs = [cost for c, cost in curve if c <= checks]
    return costs[-1] if costs else float("nan")


def path_is_free(space, path, step=0.01):
    return all(space.is_valid(q) for a, b in zip(path[:-1], path[1:]) for q in space.discretize(a, b, step))


def fmt(x):
    return "  no path" if np.isnan(x) else f"{x:8.2f}"


def ompl_rows(space, seed, seconds):
    """OMPL's anytime planners at fixed time budgets (OMPL counts time, not checks)."""
    from planners.ompl import OMPLPlanner, seed_once

    seed_once(seed)  # OMPL honours a seed once per process
    print(f"\nOMPL, {'/'.join(f'{s:g}' for s in seconds)} s budgets (one fresh run each; time, so it varies by machine):")
    for name in ("Informed RRT*", "BIT*"):
        costs = []
        for s in seconds:
            path = OMPLPlanner(space, name).plan(demo00.Q_START, demo00.Q_GOAL, timeout=s)
            costs.append(float("nan") if path is None else compute_path_length(path))
        print(f"  {name:<14}" + "".join(fmt(c) for c in costs) + " rad")


def draw_curves(ax, curves, budget, colors=None):
    """Median cost against collision checks on ``ax``, with the min-max band over seeds (chapter 13's figure too).

    A variant with one point per run (``rrt_star`` as shipped) stopped there: it is drawn up to its stop, with a cross.
    """
    ended = {name for name, per_seed in curves.items() if all(len(c) <= 1 for c in per_seed)}
    start = max(c[0][0] for name, per_seed in curves.items() if name not in ended for c in per_seed if c)
    grid = np.linspace(start, budget, 200)
    for k, (name, per_seed) in enumerate(curves.items()):
        color = None if colors is None else colors[k]
        if name in ended:
            stop = float(np.median([c[0][0] for c in per_seed]))
            cost = float(np.median([c[0][1] for c in per_seed]))
            ax.plot([stop], [cost], marker="X", ms=9, ls="none", color=color, mec="white", zorder=5,
                    label=f"{name} (stops at {stop / 1000:.1f}k)")
            continue
        costs = np.array([[cost_at(c, g) for g in grid] for c in per_seed])
        ax.plot(grid, np.nanmedian(costs, axis=0), label=name, color=color, lw=2, ls="--" if k == 1 else "-")
        ax.fill_between(grid, np.nanmin(costs, axis=0), np.nanmax(costs, axis=0), alpha=0.2, color=color, lw=0)
    ax.annotate(f"curves start at {start / 1000:.0f}k checks,\nwhen every seed has a path", (start, 0.3),
                xycoords=("data", "axes fraction"), ha="left", va="bottom", fontsize=9, color="#444444")
    ax.axhline(STRAIGHT_LINE, ls="--", c="grey", lw=1, label=f"straight line, blocked ({STRAIGHT_LINE:.2f})")
    ax.axhline(SHORTEST_FOUND, ls=":", c="grey", lw=1, label=f"shortest found ({SHORTEST_FOUND})")
    ax.set(xlabel="collision checks", ylabel="path length [rad]", title="Cost of the best path so far")


def plot(curves, path, budget):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 4))
    draw_curves(ax, curves, budget)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    print(f"wrote {path}")


def main():
    parser = argparse.ArgumentParser(description="Informed RRT* against chapter 05's rrt_star on demo 00's scene")
    parser.add_argument("--headless", action="store_true", help="accepted for CI; this demo never opens a viewer")
    parser.add_argument("--seeds", type=int, default=1, help="seeds 1..N (default 1)")
    parser.add_argument("--full", action="store_true", help="demo 00's own box, joints to ±2π: slow, about 1.5 min a seed")
    parser.add_argument("--iters", type=int, help="iteration budget per run (default 2000; 40000 with --full)")
    parser.add_argument("--ompl", action="store_true", help="add OMPL's Informed RRT* and BIT* (one-turn box only)")
    parser.add_argument("--plot", metavar="PNG", help="write the cost-against-checks curves to PNG")
    args = parser.parse_args()
    if args.ompl and (args.full or not OMPL_AVAILABLE):
        parser.error("--ompl needs OMPL installed, and runs only on the one-turn box (leave out --full)")
    iters = args.iters or (40_000 if args.full else 2_000)
    budgets = BUDGETS if not args.full else (10_000, 40_000, 120_000)

    print("=== Chapter 13: Informed RRT* on demo 00's scene ===")
    print(f"box: {'demo 00 (±2π)' if args.full else 'one turn per joint (±π)'}; {iters} iterations per run; "
          f"straight line (blocked) {STRAIGHT_LINE:.2f} rad, shortest found {SHORTEST_FOUND} rad\n")
    space = make_space(args.full)
    curves = {name: [] for name in VARIANTS}
    for seed in range(1, args.seeds + 1):
        print(f"seed {seed}: path length [rad] after this many collision checks")
        print(f"  {'':<22}{'first path':>12}" + "".join(f"{b:>9,}" for b in budgets) + "   free at 0.01 rad")
        for name in VARIANTS:
            t0 = time.perf_counter()
            path, curve = run(space, name, seed, iters)
            curves[name].append(curve)
            first = f"{curve[0][1]:6.2f}@{curve[0][0]:,}" if curve else "none"
            free = "-" if path is None else str(path_is_free(space, path))
            print(f"  {name:<22}{first:>12}" + "".join(fmt(cost_at(curve, b)) for b in budgets)
                  + f"   {free}  ({time.perf_counter() - t0:.1f} s)")
        if curves[VARIANTS[2]][-1]:
            lo, hi = space.lower, space.upper
            first, last = curves[VARIANTS[2]][-1][0][1], curves[VARIANTS[2]][-1][-1][1]
            ratio = [ellipsoid_volume_ratio(demo00.Q_START, demo00.Q_GOAL, c, lo, hi) for c in (first, last)]
            print(f"  informed sampling draws from 1 in {1 / ratio[0]:,.0f} of the box at the first path "
                  f"({first:.2f} rad), 1 in {1 / ratio[1]:,.0f} at the last ({last:.2f} rad)")
        print("  (as shipped, 'first path' is the path it stopped with, and its checks the total it spent)\n")
    if args.ompl:
        ompl_rows(space, 1, (1.0, 5.0))
    if args.plot:
        plot(curves, args.plot, budgets[-1])


if __name__ == "__main__":
    main()
