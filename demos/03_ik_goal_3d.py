#!/usr/bin/env python3
"""
Demo 03: An IK Goal in the 3D Viewer, with Obstacle Avoidance.

Uses the 3D viewer (viser) in the browser: no display server required,
just open the printed URL in any browser.

Features demonstrated:
- The 3D viewer, with the tool's frame (RGB axes), the goal pose's frame and the TCP-vs-goal error
- UR5 model loaded from its URDF and meshes
- Exact UR analytical IK for goal pose specification
- Shared ``Scene`` keeping collision shapes and drawn obstacles identical
- Path smoothing and TOPP-RA trajectory playback with EE trail

Run with: python demos/03_ik_goal_3d.py
"""

import argparse
import os

import numpy as np

from core.collision_manager import Box, Sphere
from core.path_smoothing import smooth_path
from core.pose_utils import IKSolver
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, ScratchPlanner
from visualization.scene import HeadlessVisualizer, Scene, SceneObstacle
from visualization.viser_visualizer import VISER_AVAILABLE, ViserVisualizer

UR5_VELOCITY_LIMITS = np.array([3.15, 3.15, 3.15, 3.2, 3.2, 3.2])
UR5_ACCEL_LIMITS = np.array([2.0, 2.0, 2.0, 2.0, 2.0, 2.0])

SAFE_START_CONFIGS = [
    np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0]),
    np.array([0.0, -np.pi / 2, np.pi / 3, -np.pi / 3, -np.pi / 2, 0.0]),
]

SCENE = Scene(
    obstacles=[
        SceneObstacle(
            shape=Box(np.array([0.4, 0.0, 0.4]), np.array([0.15, 0.15, 0.4])),
            color=(1.0, 0.2, 0.2, 0.7),
            label="center box",
        ),
        SceneObstacle(
            shape=Sphere(np.array([0.0, 0.5, 0.3]), radius=0.1),
            color=(0.2, 1.0, 0.2, 0.7),
            label="side sphere",
        ),
    ]
)


def main():
    parser = argparse.ArgumentParser(description="An IK goal in the 3D viewer")
    parser.add_argument("--headless", action="store_true", help="Run non-interactively, without the viewer or input()")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))

    if not headless and not VISER_AVAILABLE:
        print('ERROR: viser not installed. Install with: pip install -e ".[viser]"')
        raise SystemExit(1)

    print("=== Demo 03: IK goal in the 3D viewer ===\n")

    robot = UR5RobotModel()
    SCENE.apply_collision(robot)
    fk = robot.kinematics
    ik_solver = IKSolver(robot)
    state_space = JointStateSpace(robot)

    viz_cm = HeadlessVisualizer() if headless else ViserVisualizer(open_browser=True, fk=fk)
    with viz_cm as viz:
        print(f"==> Open in browser: {viz.url}")
        if not headless:
            print("\nOpen the URL above in your browser, then press Enter to continue.")
            input()

        print("Adding obstacles...")
        SCENE.draw(viz)

        goal_pos = np.array([0.4, 0.3, 0.5])
        goal_rot = np.eye(3)

        print("Solving IK for goal...")
        q_start = next(
            (q for q in SAFE_START_CONFIGS if not robot.in_collision(q)),
            SAFE_START_CONFIGS[1],
        )
        T_goal = np.eye(4)
        T_goal[:3, :3] = goal_rot
        T_goal[:3, 3] = goal_pos
        q_goal = ik_solver.solve(T_goal, reference_q=q_start, collision_check=robot.in_collision)
        if q_goal is None:
            print("IK failed — using fallback goal config")
            q_goal = SAFE_START_CONFIGS[1]

        viz.set_goal(T_goal)                       # the goal pose's frame, and the tool's distance from it
        print(f"Start config: {np.round(q_start, 3)}")
        print(f"Goal config:  {np.round(q_goal, 3)}")

        viz.visualize_configuration(q_start)
        if not headless:
            print("\nShowing start config. Press Enter to plan...")
            input()

        print("Planning with RRT-Connect...")
        if OMPL_AVAILABLE:
            from planners import OMPLPlanner

            planner = OMPLPlanner(state_space, "RRT-Connect", seed=1)
        else:
            planner = ScratchPlanner(state_space, "RRT-Connect", seed=1)
        result = planner.plan(q_start, q_goal, timeout=10.0)

        if result is None:
            print("Planning failed.")
            return

        path = smooth_path(
            result,
            collision_check=robot.in_collision,
            shortcut_iterations=50,
            joint_limits=robot.joint_limits(),
        )
        print(f"Path found: {len(path)} waypoints")

        viz.visualize_path(path)
        if not headless:
            print("Planned path shown. Press Enter to parameterize and execute...")
            input()

        parameterizer = ToppraTimeParameterizer(v_max=UR5_VELOCITY_LIMITS, a_max=UR5_ACCEL_LIMITS)
        time_stamps, trajectory = parameterizer.compute(path)
        print(f"Trajectory: {len(trajectory)} points over {time_stamps[-1]:.2f}s")

        print("Executing trajectory...")
        viz.visualize_trajectory(
            trajectory,
            time_stamps=time_stamps,
            real_time=not headless,
            speed=1.0,
            show_ee_trail=True,
        )

        if not headless:
            print("\nDone. Browser window remains open. Press Enter to exit.")
            input()


if __name__ == "__main__":
    main()
