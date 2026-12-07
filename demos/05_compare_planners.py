#!/usr/bin/env python3
"""
Demo 05: Compare from-scratch NumPy planners against OMPL across seeded runs.

Tests the readable from-scratch algorithms (``planners.scratch``) alongside the
production OMPL C++ bindings (``planners.PLANNERS``) and reports success rate
plus median and interquartile range (IQR) of planning time, path length, and
trajectory duration.

The problem is the one demos/05_planners_meshcat.py draws: swing the UR5 base a quarter turn while a
10 cm sphere blocks the straight joint-space line, so every planner really has to plan around it.

Planning bounds: one turn per joint (-pi..pi, ``UR5OneTurn``), not the URDF's -2pi..2pi that demo 00 and the
exercises use: the same poses in a 32x smaller box, which single-tree RRT and RRT* need (docs/05, "Why demo 05
plans in a ±π box").
"""

import argparse
import os

import numpy as np

from core.collision_manager import ShapeCollisionManager, Sphere
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.ruckig_parameterization import RuckigTimeParameterizer
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, SCRATCH_PLANNERS, benchmark, print_comparison_table


class UR5OneTurn(UR5RobotModel):
    """The UR5 planned inside one turn per joint (-pi..pi), as in demos/05_planners_meshcat.py.

    Same poses as the URDF's -2pi..2pi, but a 2**5 = 32x smaller box to sample, which is what gives
    single-tree RRT and RRT* a fair chance against bidirectional RRT-Connect.
    """

    def joint_limits(self):
        lower, upper = super().joint_limits()
        return np.maximum(lower, -np.pi), np.minimum(upper, np.pi)


def main():
    """Run seeded planner benchmark across scratch and/or OMPL backends."""
    parser = argparse.ArgumentParser(description="Compare scratch and OMPL planners over seeded runs")
    parser.add_argument(
        "--backend",
        choices=["both", "scratch", "ompl"],
        default="both" if OMPL_AVAILABLE else "scratch",
        help="Which planner backend(s) to benchmark (default: both when OMPL is installed)",
    )
    parser.add_argument(
        "--parameterizer",
        choices=["toppra", "ruckig"],
        default="toppra",
        help="Time parameterizer to use (default: toppra)",
    )
    parser.add_argument("--runs", type=int, default=5, help="Runs per planner (default: 5)")
    parser.add_argument("--seed", type=int, default=1, help="Base RNG seed >= 1 (default: 1)")
    parser.add_argument("--timeout", type=float, default=2.0, help="Timeout per run in seconds")
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run non-interactively (for CI; skips interactive prompts/plots)",
    )
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))
    n_runs = min(args.runs, 2) if headless else args.runs
    timeout = min(args.timeout, 0.5) if headless else args.timeout

    if args.backend in ("ompl", "both") and not OMPL_AVAILABLE:
        if args.backend == "ompl":
            raise ImportError("OMPL requested but not installed. Install with: pip install ompl")
        print("OMPL not installed — falling back to --backend scratch.")
        args.backend = "scratch"

    print("=" * 105)
    print(
        f"BACKEND: {args.backend.upper()} | PARAMETERIZER: {args.parameterizer.upper()} "
        f"| RUNS: {n_runs} | SEED: {args.seed}"
    )
    print("=" * 105)

    robot = UR5OneTurn()
    robot.set_collision_manager(ShapeCollisionManager(robot, [Sphere(np.array([0.25, 0.25, 0.5]), 0.1)]))
    state_space = JointStateSpace(robot)

    q_start = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    q_goal = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])

    dof = state_space.dim
    v_max = np.ones(dof) * 1.0
    a_max = np.ones(dof) * 2.0
    if args.parameterizer == "ruckig":
        param = RuckigTimeParameterizer(v_max, a_max, np.ones(dof) * 5.0)
    else:
        param = ToppraTimeParameterizer(v_max, a_max)

    print(f"Start: {np.round(q_start, 2)}")
    print(f"Goal:  {np.round(q_goal, 2)}")
    print("Obstacle: 10 cm sphere at (0.25, 0.25, 0.5) m. Planning bounds: one turn per joint (-pi..pi).\n")

    results = {}
    if args.backend in ("scratch", "both"):
        scratch_res = benchmark(
            state_space,
            q_start,
            q_goal,
            planners=list(SCRATCH_PLANNERS.keys()),
            n_runs=n_runs,
            timeout=timeout,
            seed=args.seed,
            step_size=None,
            parameterizer=param,
            backend="scratch",
        )
        prefix = "Scratch " if args.backend == "both" else ""
        for name, metrics in scratch_res.items():
            results[f"{prefix}{name}"] = metrics

    if args.backend in ("ompl", "both"):
        from planners import PLANNERS

        ompl_res = benchmark(
            state_space,
            q_start,
            q_goal,
            planners=list(PLANNERS.keys()),
            n_runs=n_runs,
            timeout=timeout,
            seed=args.seed,
            step_size=None,  # each OMPL planner keeps its own default range (RRT*: 1.0 rad)
            parameterizer=param,
            backend="ompl",
        )
        prefix = "OMPL " if args.backend == "both" else ""
        for name, metrics in ompl_res.items():
            results[f"{prefix}{name}"] = metrics

    print_comparison_table(results, title="PLANNER COMPARISON RESULTS")


if __name__ == "__main__":
    main()
