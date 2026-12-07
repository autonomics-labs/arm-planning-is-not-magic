#!/usr/bin/env python3
"""
Demo 05 (Meshcat): Multi-Planner Trajectory Visualization in Meshcat.

Runs multiple motion planners on the same problem and overlays all trajectories
in a browser tab via meshcat — no display server required. Use this to compare:
- Path quality (smoothness, directness)
- Planning time per algorithm
- Trajectory duration after TOPP-RA parameterization

Each planner's EE path is drawn in a distinct color.

Planning bounds: one turn per joint (-pi..pi, ``UR5OneTurn``), not the URDF's -2pi..2pi that demo 00 and the
exercises use: the same poses in a 32x smaller box, which single-tree RRT and RRT* need (docs/05, "Why demo 05
plans in a ±π box").

Run locally:
    python demos/05_planners_meshcat.py
    python demos/05_planners_meshcat.py --planners RRT RRT-Connect "RRT*"
    python demos/05_planners_meshcat.py --execute
    python demos/05_planners_meshcat.py --execute --speed 0.75

The script prints the Meshcat viewer URL to open in your browser.

Or optionally inside Docker:
    docker run --rm -p 7000:7000 arm-planning-is-not-magic:ci \\
        python3 demos/05_planners_meshcat.py
"""

import argparse
import os
import time

import numpy as np

from core.collision_manager import Sphere
from core.path_smoothing import smooth_path
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, SCRATCH_PLANNERS, benchmark, print_comparison_table
from visualization.scene import HeadlessVisualizer, Scene, SceneObstacle

try:
    from visualization.meshcat_visualizer import MeshcatVisualizer
except ImportError:
    MeshcatVisualizer = None


# Single-tree planners grow from the start only, so they get twice the base budget. RRT* also keeps
# rewiring for a shorter path until its budget runs out, so it always uses all of it.
_SINGLE_TREE_PLANNERS = {"RRT", "RRT*"}
_SINGLE_TREE_TIMEOUT_FACTOR = 2.0


class UR5OneTurn(UR5RobotModel):
    """The UR5, planned inside one turn per joint (-pi..pi) instead of the URDF's two turns (-2pi..2pi).

    Every joint angle outside -pi..pi is the same pose as one inside it, so nothing is lost, and the
    box planners sample shrinks 2**5 = 32 times (five UR5 joints allow two turns). Single-tree RRT and
    RRT* need that: in the full box, OMPL RRT* found no path in 7 of 10 runs even with 10 s, because
    most samples land on wrapped-around copies of poses; in this box it solved 10 of 10 within 1 s.
    Bidirectional RRT-Connect solves both in well under 0.1 s. Narrower planning bounds than the URDF
    limits are an application choice (see core/robot_model.py), and a common one in MoveIt setups.
    """

    def joint_limits(self):
        lower, upper = super().joint_limits()
        return np.maximum(lower, -np.pi), np.minimum(upper, np.pi)


SCENE = Scene(
    obstacles=[
        SceneObstacle(
            shape=Sphere(np.array([0.25, 0.25, 0.5]), 0.1),
            color=(0.2, 0.7, 0.9, 0.75),
            label="mid-path sphere",
        ),
    ],
)


def main():
    backend = "ompl" if OMPL_AVAILABLE else "scratch"
    if OMPL_AVAILABLE:
        from planners import PLANNERS
        available = list(PLANNERS.keys())
        default_planners = ["RRT-Connect", "RRT*", "KPIECE1", "BKPIECE1"]
    else:
        available = list(SCRATCH_PLANNERS.keys())
        default_planners = ["RRT-Connect", "RRT*", "PRM"]

    parser = argparse.ArgumentParser(description="Compare planners in Meshcat browser")
    parser.add_argument("--planners", nargs="+", default=default_planners, choices=available)
    parser.add_argument(
        "--timeout",
        type=float,
        default=2.0,
        help="Base planning timeout (s). Single-tree planners get %gx this." % _SINGLE_TREE_TIMEOUT_FACTOR,
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Execute (animate) each planner's trajectory sequentially after paths are shown",
    )
    parser.add_argument("--speed", type=float, default=1.5, help="Trajectory playback speed multiplier")
    parser.add_argument("--headless", action="store_true", help="Skip browser server, sleeps, and wait loop")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))
    base_timeout = min(args.timeout, 1.0) if headless else args.timeout

    if not headless and MeshcatVisualizer is None:
        print("ERROR: pip install meshcat")
        raise SystemExit(1)

    print("=" * 60)
    print("MULTI-PLANNER MESHCAT VISUALIZATION")
    print("=" * 60)

    robot = UR5OneTurn(collision_manager=None)
    SCENE.apply_collision(robot)
    fk = robot.kinematics
    state_space = JointStateSpace(robot)

    q_start = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    q_goal = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    assert not robot.in_collision(q_start), "BUG: start in collision"
    assert not robot.in_collision(q_goal), "BUG: goal in collision"

    print(f"\nStart: {np.round(q_start, 2)}")
    print(f"Goal:  {np.round(q_goal, 2)}")
    print("Planning bounds: one turn per joint (-pi..pi), not the URDF's -2pi..2pi: same poses, a 32x smaller")
    print("box to sample, which gives single-tree RRT* a fair chance (see UR5OneTurn).")

    viz_cm = HeadlessVisualizer() if headless else MeshcatVisualizer(open_browser=False, fk=fk)
    with viz_cm as viz:
        print(f"\n==> Open in browser: {viz.url}")
        if not headless:
            print("Waiting 8s before planning...")
            time.sleep(8)

        SCENE.draw(viz)
        start_ee = fk.forward_kinematics(q_start)[:3, 3]
        goal_ee = fk.forward_kinematics(q_goal)[:3, 3]
        viz.add_marker(tuple(start_ee), color=(0.0, 1.0, 0.5), size=0.04)
        viz.add_marker(tuple(goal_ee), color=(1.0, 1.0, 0.0), size=0.04)
        viz.visualize_configuration(q_start)

        v_max = np.ones(state_space.dim) * 2.0
        a_max = np.ones(state_space.dim) * 1.5
        param = ToppraTimeParameterizer(v_max, a_max)
        limits = robot.joint_limits()
        planner_kwargs = {
            name: {
                "timeout": base_timeout * _SINGLE_TREE_TIMEOUT_FACTOR
                if name in _SINGLE_TREE_PLANNERS
                else base_timeout
            }
            for name in args.planners
        }

        print(f"\nRunning {len(args.planners)} planners ({backend}, base timeout={base_timeout}s)...")
        results = benchmark(
            state_space,
            q_start,
            q_goal,
            planners=args.planners,
            n_runs=1,
            timeout=base_timeout,
            seed=1,
            step_size=None,
            planner_kwargs=planner_kwargs,
            postprocess=lambda p: smooth_path(
                p, collision_check=robot.in_collision, shortcut_iterations=200, joint_limits=limits
            ),
            parameterizer=param,
            backend=backend,
        )
        print_comparison_table(results, title="PLANNER COMPARISON")
        for name, r in results.items():
            if not r["success"]:
                budget = planner_kwargs[name]["timeout"]
                print(f"  {name} found no path within {budget:g} s; try a bigger --timeout.")

        successful = {n: r for n, r in results.items() if r["success"] and r.get("trajectory") is not None}
        if not successful:
            print("\nNo successful plans to visualize!")
            if not headless:
                time.sleep(60)
            return

        viz.clear_path()
        viz.visualize_multi_planner_trajectories(
            successful,
            fk_func=lambda q: (fk.forward_kinematics(q)[:3, 3], None),
            show_labels=False,
            line_width=4,
            sample_every=2,
        )

        if args.execute:
            for name, r in successful.items():
                print(f"  Executing {name} at {args.speed}x speed...")
                viz.visualize_trajectory(
                    r["trajectory"],
                    time_stamps=r["timestamps"],
                    real_time=not headless,
                    speed=args.speed,
                    show_ee_trail=True,
                    trail_length=80,
                )
                viz.visualize_configuration(q_start)

        if not headless:
            print("\nAll paths shown. Ctrl+C to stop.")
            while True:
                time.sleep(5)


if __name__ == "__main__":
    main()
