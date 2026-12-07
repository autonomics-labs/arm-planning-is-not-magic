#!/usr/bin/env python3
"""
Demo 03: Compare all OMPL planners across repeated seeded runs.

Tests every real OMPL planner in ``planners.PLANNERS`` on the same problem
and reports success rate plus median and interquartile range (IQR) of
planning time, path length, and trajectory duration.
"""

import argparse

import numpy as np

from core.collision_manager import NullCollisionManager
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.ruckig_parameterization import RuckigTimeParameterizer
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import PLANNERS, benchmark


def print_comparison_table(results):
    """Print seeded multi-run comparison metrics in an ASCII table."""
    print("\n" + "=" * 105)
    print("PLANNER COMPARISON RESULTS (median +/- IQR)")
    print("=" * 105)

    headers = [
        "Planner",
        "Success",
        "Time med (IQR) s",
        "Length med (IQR)",
        "Waypoints",
        "Duration (s)",
    ]
    col_widths = [14, 10, 22, 22, 11, 14]

    header_row = " | ".join(h.ljust(w) for h, w in zip(headers, col_widths))
    print(header_row)
    print("-" * len(header_row))

    for name, m in results.items():
        succ = f"{m['n_success']}/{m['n_runs']}"
        if m["n_success"] > 0:
            time_str = f"{m['time_median']:.4f} ({m['time_iqr']:.4f})"
            len_str = f"{m['length_median']:.3f} ({m['length_iqr']:.3f})"
            wpts_str = f"{m['waypoints_median']}"
            dur_str = f"{m['duration_median']:.3f}"
        else:
            time_str = f"{m['time_median']:.4f} (N/A)"
            len_str = "N/A"
            wpts_str = "0"
            dur_str = "N/A"

        row = [
            name.ljust(col_widths[0]),
            succ.center(col_widths[1]),
            time_str.rjust(col_widths[2]),
            len_str.rjust(col_widths[3]),
            wpts_str.rjust(col_widths[4]),
            dur_str.rjust(col_widths[5]),
        ]
        print(" | ".join(row))

    print("=" * 105)

    successful = [(name, r) for name, r in results.items() if r["n_success"] > 0]
    if successful:
        print("\nTop 3 fastest planners (by median planning time):")
        for i, (name, m) in enumerate(sorted(successful, key=lambda x: x[1]["time_median"])[:3], 1):
            print(f"  {i}. {name:14s}: {m['time_median']:.4f}s (IQR {m['time_iqr']:.4f}s)")

        by_len = sorted(successful, key=lambda x: x[1]["length_median"])
        print(f"\nShortest median path: {by_len[0][0]} ({by_len[0][1]['length_median']:.3f} rad)")


def main():
    """Main comparison function."""
    parser = argparse.ArgumentParser(description="Compare OMPL planners over seeded runs")
    parser.add_argument(
        "--parameterizer",
        choices=["toppra", "ruckig"],
        default="toppra",
        help="Time parameterizer to use (default: toppra)",
    )
    parser.add_argument("--runs", type=int, default=10, help="Runs per planner (default: 10)")
    parser.add_argument("--seed", type=int, default=1, help="Base RNG seed >= 1 (default: 1)")
    parser.add_argument("--timeout", type=float, default=2.0, help="Timeout per run in seconds")
    args = parser.parse_args()

    print("=" * 105)
    print(f"TIME PARAMETERIZER: {args.parameterizer.upper()} | RUNS: {args.runs} | SEED: {args.seed}")
    print("=" * 105)

    robot = UR5RobotModel()
    robot.set_collision_manager(NullCollisionManager())
    state_space = JointStateSpace(robot)

    q_start = np.array([0.0, 0.927747217, 0.0, 0.642, 0.0, 0.0])
    q_goal = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])

    dof = state_space.dim
    v_max = np.ones(dof) * 1.0
    a_max = np.ones(dof) * 2.0
    if args.parameterizer == "ruckig":
        param = RuckigTimeParameterizer(v_max, a_max, np.ones(dof) * 5.0)
    else:
        param = ToppraTimeParameterizer(v_max, a_max)

    print(f"Start: {q_start}")
    print(f"Goal:  {q_goal}")
    print(f"\nBenchmarking {len(PLANNERS)} planners ({args.runs} seeded runs each)...\n")

    results = benchmark(
        state_space,
        q_start,
        q_goal,
        planners=list(PLANNERS.keys()),
        n_runs=args.runs,
        timeout=args.timeout,
        seed=args.seed,
        step_size=0.1,
        parameterizer=param,
    )
    print_comparison_table(results)


if __name__ == "__main__":
    main()
