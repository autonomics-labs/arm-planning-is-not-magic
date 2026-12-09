#!/usr/bin/env python3
"""
Demo 07: Visualization utilities for arm planning.

This demo shows how to visualize:
1. Joint-space trajectories (position, velocity, acceleration)
2. End-effector paths in 3D
3. Phase portraits
4. Robot arm configurations and animations

Plots are shown interactively one by one. Close each plot window to see the next.

Run with: python demos/07_trajectory_plots.py
"""

import argparse
import os
import sys

import matplotlib

if "--headless" in sys.argv or os.environ.get("HEADLESS"):
    matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from core.collision_manager import NullCollisionManager
from core.path_smoothing import shortcut_smoothing
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.ruckig_parameterization import RuckigTimeParameterizer
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPL_AVAILABLE, ScratchPlanner
from visualization.path_3d import (
    plot_ee_components,
    plot_ee_path_3d,
    plot_ee_path_with_waypoints,
)
from visualization.robot_visualizer import (
    RobotVisualizer,
    animate_trajectory,
)
from visualization.trajectory_plots import (
    plot_acceleration_profile,
    plot_joint_comparison,
    plot_joint_trajectory,
    plot_phase_portrait,
    plot_velocity_profile,
)


def main():
    parser = argparse.ArgumentParser(description="Visualization utilities demo")
    parser.add_argument("--headless", action="store_true", help="Skip blocking plot windows")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))
    show_plots = not headless

    print("=" * 60)
    print("ARM PLANNING VISUALIZATION DEMO")
    print("=" * 60)
    print("\nClose each plot window to see the next visualization.\n")

    # ---------------------------
    # 1. Setup robot and plan path
    # ---------------------------
    print("[1] Setting up robot and planning path...")

    robot = UR5RobotModel()
    collision_manager = NullCollisionManager()
    robot.set_collision_manager(collision_manager)
    state_space = JointStateSpace(robot)

    # Define start and goal configurations
    q_start = np.array([0.0, -np.pi/4, np.pi/3, -np.pi/2, np.pi/4, 0.0])
    q_goal = np.array([np.pi/2, -np.pi/3, np.pi/4, -np.pi/4, -np.pi/4, np.pi/2])

    # Plan path
    if OMPL_AVAILABLE:
        from planners import OMPLPlanner

        planner = OMPLPlanner(state_space, "RRT-Connect", step_size=0.1)
    else:
        planner = ScratchPlanner(state_space, "RRT-Connect", seed=1)
    path = planner.plan(q_start, q_goal, timeout=3.0)

    if path is None:
        print("ERROR: No path found!")
        return

    print(f"    Path found with {len(path)} waypoints")

    # Shortcut first: this repo's Ruckig wrapper stops at every waypoint, so timing the raw
    # zig-zag would compare one smooth TOPP-RA curve against dozens of Ruckig stops.
    path = shortcut_smoothing(path, robot.in_collision, max_iterations=100, rng=np.random.RandomState(0))
    print(f"    Shortcut to {len(path)} waypoints (Ruckig stops at each one)")

    # ---------------------------
    # 2. Time-parameterize with both TOPP-RA and Ruckig
    # ---------------------------
    print("\n[2] Time-parameterizing path...")

    dof = robot.dof()
    v_max = np.ones(dof) * 1.5  # rad/s
    a_max = np.ones(dof) * 3.0  # rad/s^2
    j_max = np.ones(dof) * 10.0  # rad/s^3

    # TOPP-RA
    toppra = ToppraTimeParameterizer(v_max, a_max)
    time_toppra, traj_toppra = toppra.compute(path)
    print(f"    TOPP-RA: {time_toppra[-1]:.3f}s duration, {len(time_toppra)} samples")

    # Ruckig
    ruckig = RuckigTimeParameterizer(v_max, a_max, j_max)
    time_ruckig, traj_ruckig = ruckig.compute(path)
    print(f"    Ruckig:  {time_ruckig[-1]:.3f}s duration, {len(time_ruckig)} samples")

    joint_names = ["Base", "Shoulder", "Elbow", "Wrist 1", "Wrist 2", "Wrist 3"]
    visualizer = RobotVisualizer(robot)

    # ---------------------------
    # 3. Show plots one by one
    # ---------------------------
    print("\n[3] Displaying visualizations (close each window to continue)...\n")

    # Plot 1: Joint trajectory
    print("    [1/11] Joint Trajectory (TOPP-RA)")
    plot_joint_trajectory(
        time_toppra, traj_toppra,
        joint_names=joint_names,
        title="TOPP-RA Joint Trajectory",
        show=show_plots
    )

    # Plot 2: Comparison
    print("    [2/11] TOPP-RA vs Ruckig Comparison")
    plot_joint_comparison(
        time_toppra, traj_toppra,
        time_ruckig, traj_ruckig,
        label_1="TOPP-RA",
        label_2="Ruckig",
        joint_names=joint_names,
        title="TOPP-RA vs Ruckig Trajectory Comparison",
        show=show_plots
    )

    # Plot 3: Velocity profile
    print("    [3/11] Velocity Profile with Limits")
    plot_velocity_profile(
        time_toppra, traj_toppra,
        v_max=v_max,
        joint_names=joint_names,
        title="TOPP-RA Velocity Profile (green = within limits)",
        show=show_plots
    )

    # Plot 4: Acceleration profile. TOPP-RA's acceleration jumps (from rest straight to the limit, and between the
    # limits at every switch): that is time-optimal timing, bang-bang with unbounded jerk, not a bug (chapter 08).
    print("    [4/11] Acceleration Profile with Limits (TOPP-RA: the jumps are by design, unbounded jerk)")
    plot_acceleration_profile(
        time_toppra, traj_toppra,
        a_max=a_max,
        joint_names=joint_names,
        title="TOPP-RA Acceleration: jumps by design (time-optimal, unbounded jerk; green = within limits)",
        show=show_plots
    )

    # Plot 5: Phase portrait
    print("    [5/11] Phase Portrait (Velocity vs Position)")
    plot_phase_portrait(
        time_toppra, traj_toppra,
        joint_indices=[0, 1, 2],  # First 3 joints
        joint_names=joint_names,
        title="Phase Portrait - First 3 Joints",
        show=show_plots
    )

    # Plot 6: 3D end-effector path
    print("    [6/11] End-Effector 3D Path")
    plot_ee_path_3d(
        traj_toppra,
        robot.fk,
        title="End-Effector Path in 3D Space",
        show=show_plots
    )

    # Plot 7: Path waypoints vs trajectory
    print("    [7/11] Path Waypoints vs Smooth Trajectory")
    plot_ee_path_with_waypoints(
        path, traj_toppra, robot.fk,
        title="Path Waypoints (orange) vs Smooth Trajectory (blue)",
        show=show_plots
    )

    # Plot 8: EE components over time
    print("    [8/11] End-Effector X/Y/Z over Time")
    plot_ee_components(
        time_toppra, traj_toppra, robot.fk,
        title="End-Effector Position Components",
        show=show_plots
    )

    # Plot 9: Robot start configuration
    print("    [9/11] Robot Start Configuration")
    visualizer.plot_configuration(
        q_start,
        title="Start Configuration",
        show=show_plots
    )

    # Plot 10: Trajectory snapshots
    print("    [10/11] Trajectory Snapshots")
    visualizer.plot_trajectory_snapshots(
        traj_toppra,
        n_snapshots=7,
        title="Trajectory Motion (green=start, red=end)",
        show=show_plots
    )

    # Plot 11: Trajectory animation
    print("    [11/11] Trajectory Animation")
    viz = RobotVisualizer(robot)
    anim = animate_trajectory(traj_toppra, viz)  # noqa: F841
    if headless:
        # Draw its first frame off-screen. An animation that never drew makes matplotlib warn, from its own file, as
        # it is garbage-collected, though nothing is wrong.
        plt.gcf().canvas.draw()
        plt.close("all")
    else:
        plt.show()

    # ---------------------------
    # Summary
    # ---------------------------
    print("\n" + "=" * 60)
    print("VISUALIZATION COMPLETE")
    print("=" * 60)

    print("\nTo create an animation, run:")
    print("  from visualization.robot_visualizer import animate_trajectory, RobotVisualizer")
    print("  import matplotlib.pyplot as plt")
    print("  viz = RobotVisualizer()")
    print("  anim = animate_trajectory(trajectory, viz)")
    print("  plt.show()  # Or save with save_path='robot.gif'")


if __name__ == "__main__":
    main()
