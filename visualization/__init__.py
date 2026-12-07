"""Visualization utilities for robot arm motion planning.

Import from the modules:
- visualization.trajectory_plots: joint-space trajectories (position, velocity, acceleration vs time)
- visualization.path_3d: end-effector paths in 3D Cartesian space
- visualization.robot_visualizer: simple stick-figure robot arm animations
- visualization.scene: shared obstacle scenes (Scene, SceneObstacle) and HeadlessVisualizer
- visualization.meshcat_visualizer: Meshcat browser-based 3D visualization (MeshcatVisualizer)

`from visualization import Scene` and the other package-level names still work, but are deprecated since 1.1.0
and will be removed in 2.0.0. Importing the package itself loads nothing heavy (no matplotlib, no meshcat).
"""

import importlib
import warnings

_MODULE_OF = {
    "plot_joint_trajectory": "visualization.trajectory_plots",
    "plot_joint_comparison": "visualization.trajectory_plots",
    "plot_velocity_profile": "visualization.trajectory_plots",
    "plot_acceleration_profile": "visualization.trajectory_plots",
    "plot_phase_portrait": "visualization.trajectory_plots",
    "plot_ee_path_3d": "visualization.path_3d",
    "plot_ee_path_with_waypoints": "visualization.path_3d",
    "RobotVisualizer": "visualization.robot_visualizer",
    "animate_trajectory": "visualization.robot_visualizer",
    "HeadlessVisualizer": "visualization.scene",
    "Scene": "visualization.scene",
    "SceneObstacle": "visualization.scene",
    "MeshcatVisualizer": "visualization.meshcat_visualizer",
    "MESHCAT_AVAILABLE": "visualization.meshcat_visualizer",
}


def _meshcat_installed() -> bool:
    """True if meshcat can be imported, found without importing it (a test double in sys.modules counts)."""
    import importlib.util
    import sys

    if "meshcat" in sys.modules:
        return True
    try:
        return importlib.util.find_spec("meshcat") is not None
    except (ImportError, ValueError):
        return False


def __getattr__(name):
    """Deprecated package-level names: warn, then hand back the name from its module."""
    if name not in _MODULE_OF:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    module = _MODULE_OF[name]
    warnings.warn(f"`from visualization import {name}` is deprecated and will be removed in 2.0.0; "
                  f"use `from {module} import {name}`.", DeprecationWarning, stacklevel=2)
    # As before 1.1.0: these two answer without importing meshcat, and MeshcatVisualizer is None without it.
    if name == "MESHCAT_AVAILABLE":
        value = _meshcat_installed()
    elif name == "MeshcatVisualizer" and not _meshcat_installed():
        value = None
    else:
        value = getattr(importlib.import_module(module), name)
    # Keep it, so later lookups stop coming here: `from visualization import X` looks a name up twice (once to
    # see whether X is a submodule), and the warning should show once.
    globals()[name] = value
    return value


__all__ = list(_MODULE_OF)  # `from visualization import *` keeps working (with the warnings) until 2.0.0
