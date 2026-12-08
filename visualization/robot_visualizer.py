"""Simple stick-figure robot arm visualization.

This module provides a basic 3D visualization of a 6-DOF robot arm
as a stick figure driven by the robot model's URDF link positions, useful for:
- Understanding robot configurations
- Animating trajectories
- Debugging planning results

For interactive 3D browser visualization, see visualization.viser_visualizer.ViserVisualizer.
"""

from typing import Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d import Axes3D

from core.robot_model import UR5RobotModel


class RobotVisualizer:
    """
    Simple stick-figure visualizer for 6-DOF robot arms.

    Delegates forward kinematics to ``robot.link_positions(q)`` so the
    stick figure matches the authoritative URDF geometry used by planning
    and collision checking.
    """

    def __init__(
        self,
        robot: Optional[UR5RobotModel] = None,
        base_position: Tuple[float, float, float] = (0, 0, 0),
    ):
        """
        Initialize the robot visualizer.

        Args:
            robot: Robot model exposing ``link_positions(q)`` (defaults to ``UR5RobotModel()``)
            base_position: (x, y, z) offset applied to all rendered link positions
        """
        self._robot = UR5RobotModel() if robot is None else robot
        self.base = np.array(base_position, dtype=float)

    def compute_joint_positions(self, q: np.ndarray) -> np.ndarray:
        """Return 3D world-space link chain points for ``q`` from ``robot.link_positions(q)``."""
        return self._robot.link_positions(q) + self.base

    def plot_configuration(
        self,
        q: np.ndarray,
        ax: Optional[Axes3D] = None,
        title: str = "Robot Configuration",
        show_joints: bool = True,
        link_color: str = 'blue',
        joint_color: str = 'red',
        figsize: Tuple[int, int] = (10, 8),
        show: bool = True,
    ) -> Tuple[Figure, Axes3D]:
        """
        Plot a single robot configuration.

        Args:
            q: Joint angles, shape (6,)
            ax: Optional existing 3D axes
            title: Plot title
            show_joints: If True, mark joint positions
            link_color: Color for robot links
            joint_color: Color for joint markers
            figsize: Figure size
            show: If True, display immediately

        Returns:
            (figure, axes) tuple
        """
        if ax is None:
            fig = plt.figure(figsize=figsize)
            ax = fig.add_subplot(111, projection='3d')
        else:
            fig = ax.get_figure()

        positions = self.compute_joint_positions(q)

        # Plot links
        ax.plot(positions[:, 0], positions[:, 1], positions[:, 2],
                color=link_color, linewidth=3, marker='', zorder=1)

        if show_joints:
            # Plot joints
            ax.scatter(positions[:, 0], positions[:, 1], positions[:, 2],
                       color=joint_color, s=100, marker='o', zorder=2)

            # Mark base
            ax.scatter(*self.base, color='black', s=200, marker='s',
                       label='Base', zorder=3)

            # Mark end effector
            ax.scatter(*positions[-1], color='green', s=150, marker='^',
                       label='End Effector', zorder=3)

        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')
        ax.set_title(title)

        # Set reasonable axis limits
        all_coords = positions.flatten()
        margin = 0.2
        max_val = max(abs(all_coords.min()), abs(all_coords.max())) + margin
        ax.set_xlim(-max_val, max_val)
        ax.set_ylim(-max_val, max_val)
        ax.set_zlim(-0.1, max_val * 1.5)

        if show_joints:
            ax.legend()

        if show:
            plt.show()

        return fig, ax

    def plot_trajectory_snapshots(
        self,
        trajectory: np.ndarray,
        n_snapshots: int = 5,
        title: str = "Trajectory Snapshots",
        figsize: Tuple[int, int] = (12, 8),
        show: bool = True,
    ) -> Figure:
        """
        Plot multiple configurations from a trajectory.

        Shows the robot at evenly spaced time steps to visualize
        the overall motion.

        Args:
            trajectory: Joint trajectory, shape (N, 6)
            n_snapshots: Number of configurations to show
            title: Plot title
            figsize: Figure size
            show: If True, display immediately

        Returns:
            matplotlib Figure object
        """
        fig = plt.figure(figsize=figsize)
        ax = fig.add_subplot(111, projection='3d')

        n_points = len(trajectory)
        indices = np.linspace(0, n_points - 1, n_snapshots, dtype=int)

        # Color gradient from green (start) to red (end)
        colors = plt.cm.coolwarm(np.linspace(0, 1, n_snapshots))

        for i, (idx, color) in enumerate(zip(indices, colors)):
            q = trajectory[idx]
            positions = self.compute_joint_positions(q)

            alpha = 0.3 + 0.7 * (i / (n_snapshots - 1))
            ax.plot(positions[:, 0], positions[:, 1], positions[:, 2],
                    color=color, linewidth=2, alpha=alpha)

        # Mark start and end clearly
        start_pos = self.compute_joint_positions(trajectory[0])
        end_pos = self.compute_joint_positions(trajectory[-1])

        ax.scatter(*start_pos[-1], color='green', s=200, marker='o',
                   label='Start', zorder=10, edgecolors='black', linewidths=2)
        ax.scatter(*end_pos[-1], color='red', s=200, marker='s',
                   label='End', zorder=10, edgecolors='black', linewidths=2)

        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_zlabel('Z (m)')
        ax.set_title(f"{title}\n({n_snapshots} snapshots)")
        ax.legend()

        # Set axis limits based on all positions
        all_positions = []
        for idx in indices:
            all_positions.append(self.compute_joint_positions(trajectory[idx]))
        all_positions = np.vstack(all_positions)

        margin = 0.2
        for i, (setter, getter) in enumerate([
            (ax.set_xlim, lambda p: (p[:, 0].min(), p[:, 0].max())),
            (ax.set_ylim, lambda p: (p[:, 1].min(), p[:, 1].max())),
            (ax.set_zlim, lambda p: (p[:, 2].min(), p[:, 2].max())),
        ]):
            vmin, vmax = getter(all_positions)
            setter(vmin - margin, vmax + margin)

        if show:
            plt.show()

        return fig


def animate_trajectory(
    trajectory: np.ndarray,
    visualizer: Optional[RobotVisualizer] = None,
    interval: int = 50,
    title: str = "Robot Trajectory Animation",
    figsize: Tuple[int, int] = (10, 8),
    save_path: Optional[str] = None,
) -> FuncAnimation:
    """
    Create an animation of the robot moving through a trajectory.

    Args:
        trajectory: Joint trajectory, shape (N, 6)
        visualizer: RobotVisualizer instance (creates default if None)
        interval: Milliseconds between frames
        title: Animation title
        figsize: Figure size
        save_path: If provided, save animation to this file (e.g., 'anim.gif')

    Returns:
        matplotlib FuncAnimation object
    """
    if visualizer is None:
        visualizer = RobotVisualizer()

    fig = plt.figure(figsize=figsize)
    ax = fig.add_subplot(111, projection='3d')

    # Compute all positions for axis limits
    all_positions = []
    for q in trajectory:
        all_positions.append(visualizer.compute_joint_positions(q))
    all_positions = np.vstack(all_positions)

    margin = 0.2
    ax.set_xlim(all_positions[:, 0].min() - margin, all_positions[:, 0].max() + margin)
    ax.set_ylim(all_positions[:, 1].min() - margin, all_positions[:, 1].max() + margin)
    ax.set_zlim(all_positions[:, 2].min() - margin, all_positions[:, 2].max() + margin)

    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')

    # Initialize plot elements
    line, = ax.plot([], [], [], 'b-', linewidth=3)
    joints = ax.scatter([], [], [], color='red', s=100)
    ee_trail, = ax.plot([], [], [], 'g--', linewidth=1, alpha=0.5)

    time_text = ax.text2D(0.02, 0.95, '', transform=ax.transAxes)

    ee_history = []

    def init():
        line.set_data([], [])
        line.set_3d_properties([])
        joints._offsets3d = ([], [], [])
        ee_trail.set_data([], [])
        ee_trail.set_3d_properties([])
        time_text.set_text('')
        return line, joints, ee_trail, time_text

    def update(frame):
        q = trajectory[frame]
        positions = visualizer.compute_joint_positions(q)

        line.set_data(positions[:, 0], positions[:, 1])
        line.set_3d_properties(positions[:, 2])

        joints._offsets3d = (positions[:, 0], positions[:, 1], positions[:, 2])

        # Update end-effector trail
        ee_history.append(positions[-1].copy())
        if len(ee_history) > 1:
            trail = np.array(ee_history)
            ee_trail.set_data(trail[:, 0], trail[:, 1])
            ee_trail.set_3d_properties(trail[:, 2])

        progress = 100 * frame / (len(trajectory) - 1)
        time_text.set_text(f'Frame: {frame}/{len(trajectory)-1} ({progress:.0f}%)')

        return line, joints, ee_trail, time_text

    ax.set_title(title)

    anim = FuncAnimation(
        fig, update, init_func=init,
        frames=len(trajectory), interval=interval, blit=False
    )

    if save_path:
        print(f"Saving animation to {save_path}...")
        anim.save(save_path, writer='pillow', fps=1000//interval)
        print("Done!")

    return anim
