"""Visualization utilities for robot arm motion planning.

This module provides tools to visualize:
- Joint-space trajectories (position, velocity, acceleration vs time)
- End-effector paths in 3D Cartesian space
- Simple stick-figure robot arm animations
- Meshcat browser-based 3D visualization and shared obstacle scenes

Usage:
    from visualization import plot_joint_trajectory, plot_ee_path_3d, RobotVisualizer
    from visualization import MeshcatVisualizer, Scene, SceneObstacle
"""

from visualization.scene import (
    HeadlessVisualizer,
    Scene,
    SceneObstacle,
)

# The plotting helpers need matplotlib, which takes a few tenths of a second to load, so
# they are imported on first use (see __getattr__ below). `from visualization import
# plot_joint_trajectory` works exactly as before; scripts that only need Scene skip it.
_PLOTTING = {
    "plot_ee_path_3d": "visualization.path_3d",
    "plot_ee_path_with_waypoints": "visualization.path_3d",
    "RobotVisualizer": "visualization.robot_visualizer",
    "animate_trajectory": "visualization.robot_visualizer",
    "plot_acceleration_profile": "visualization.trajectory_plots",
    "plot_joint_comparison": "visualization.trajectory_plots",
    "plot_joint_trajectory": "visualization.trajectory_plots",
    "plot_phase_portrait": "visualization.trajectory_plots",
    "plot_velocity_profile": "visualization.trajectory_plots",
}

def _installed(module: str) -> bool:
    """True if a module can be located. Treats already-imported modules
    (including test mocks without a spec) as available."""
    import importlib.util
    import sys

    if module in sys.modules:
        return True
    try:
        return importlib.util.find_spec(module) is not None
    except (ImportError, ValueError):
        return False


def _meshcat_available() -> bool:
    return _installed("meshcat")


MESHCAT_AVAILABLE = _meshcat_available()


def __getattr__(name):
    """Lazily import MeshcatVisualizer and the plotting helpers only when first accessed."""
    if name in _PLOTTING:
        import importlib

        return getattr(importlib.import_module(_PLOTTING[name]), name)
    if name == "MeshcatVisualizer":
        if not MESHCAT_AVAILABLE:
            return None
        from visualization.meshcat_visualizer import MeshcatVisualizer

        return MeshcatVisualizer
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    # Joint-space plots
    "plot_joint_trajectory",
    "plot_joint_comparison",
    "plot_velocity_profile",
    "plot_acceleration_profile",
    "plot_phase_portrait",
    # 3D path plots
    "plot_ee_path_3d",
    "plot_ee_path_with_waypoints",
    # Robot visualization
    "RobotVisualizer",
    "animate_trajectory",
    # Scene & Meshcat visualization
    "HeadlessVisualizer",
    "Scene",
    "SceneObstacle",
    "MeshcatVisualizer",
    "MESHCAT_AVAILABLE",
]
