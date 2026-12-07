"""
Smoke tests for demo scripts — verify they import cleanly, define main(),
do not duplicate shared helpers, and keep collision vs drawn Scene obstacles aligned.
"""

import importlib
import inspect
import sys
import types
from unittest.mock import MagicMock

import numpy as np
import pytest

from core.collision_manager import Box, Cylinder, Sphere

# ---------------------------------------------------------------------------
# Heavy-dep mocks
# ---------------------------------------------------------------------------


def _make_ompl_mock():
    """Build a minimal ompl mock that satisfies planner imports."""
    ompl = types.ModuleType("ompl")
    ompl.base = MagicMock()
    ompl.geometric = MagicMock()
    ompl.util = MagicMock()
    return ompl


def _make_meshcat_mock():
    mock = MagicMock()
    mock.Visualizer.return_value = MagicMock()
    mock.Visualizer.return_value.url.return_value = "http://127.0.0.1:7000/static/"
    return mock


def _make_ruckig_mock():
    """Mock the ruckig C extension so it is never imported as a real .so."""
    mock = MagicMock()
    mock.Ruckig = MagicMock()
    mock.InputParameter = MagicMock()
    mock.OutputParameter = MagicMock()
    mock.Result = MagicMock()
    mock.Result.Working = MagicMock()
    return mock


# ---------------------------------------------------------------------------
# Module eviction and demo import helper
# ---------------------------------------------------------------------------

_EVICT_PREFIXES = ("demos", "visualization")
_REPO_PACKAGES = {"core", "parameterization", "planners", "demos", "visualization", "exercises", "tools"}


def _evict_modules(prefixes=_EVICT_PREFIXES):
    """Remove matching local modules from sys.modules so mocks don't persist."""
    to_remove = [
        key for key in list(sys.modules)
        if any(key == p or key.startswith(p + ".") for p in prefixes)
    ]
    for key in to_remove:
        del sys.modules[key]


def _import_demo(module_name: str):
    """Import a demo module with heavy deps mocked. Returns the module."""
    _evict_modules()

    mocks = {
        "meshcat": _make_meshcat_mock(),
        "meshcat.geometry": MagicMock(),
        "meshcat.transformations": MagicMock(),
        "yourdfpy": MagicMock(),
        "ruckig": _make_ruckig_mock(),
    }
    evict_after = list(_EVICT_PREFIXES)
    try:
        import ompl  # noqa: F401
    except ImportError:
        _evict_modules(("planners",))
        mocks.update({
            "ompl": _make_ompl_mock(),
            "ompl.base": MagicMock(),
            "ompl.geometric": MagicMock(),
            "ompl.util": MagicMock(),
        })
        evict_after.append("planners")

    saved = {k: sys.modules[k] for k in mocks if k in sys.modules}
    imported_before = set(sys.modules)
    sys.modules.update(mocks)
    try:
        mod = importlib.import_module(module_name)
    finally:
        for k in mocks:
            if k in saved:
                sys.modules[k] = saved[k]
            else:
                sys.modules.pop(k, None)
        _evict_modules(tuple(evict_after))
        # A repo module first imported under the mocks (say parameterization.ruckig_parameterization) keeps
        # a reference to them; drop it too, so later tests import it again with the real dependencies.
        for key in set(sys.modules) - imported_before:
            if key.split(".")[0] in _REPO_PACKAGES:
                del sys.modules[key]
    return mod


# ---------------------------------------------------------------------------
# Demo list (Meshcat standardized; the PyBullet demos were deleted)
# ---------------------------------------------------------------------------

DEMOS = [  # in chapter order
    "demos.00_start_here",
    "demos.03_ik_goal_meshcat",
    "demos.04_collision_checking",
    "demos.05_compare_planners",
    "demos.05_planners_meshcat",
    "demos.07_plan_and_time",
    "demos.07_trajectory_plots",
    "demos.09_toppra_vs_ruckig",
    "demos.10_tracking_controller",
    "demos.11_constrained_motion",
    "demos.A1_chomp_ur5",
]


@pytest.mark.parametrize("demo", DEMOS)
def test_demo_imports_cleanly(demo):
    """Each demo must import without errors when heavy deps are mocked."""
    mod = _import_demo(demo)
    assert mod is not None


@pytest.mark.parametrize("demo", DEMOS)
def test_demo_has_main_and_headless_flag(demo):
    """Each demo must define callable main() and wire --headless support."""
    mod = _import_demo(demo)
    assert hasattr(mod, "main") and callable(mod.main)
    src = inspect.getsource(mod.main)
    assert "--headless" in src, f"{demo} must accept --headless for CI execution"


@pytest.mark.parametrize("demo", DEMOS)
def test_no_duplicated_demo_helpers(demo):
    """Demos must share planners.benchmark/print_comparison_table rather than copy-pasting."""
    mod = _import_demo(demo)
    for forbidden in ("run_planner", "run_all_planners", "print_comparison_table", "compute_path_length"):
        defined_locally = (
            hasattr(mod, forbidden)
            and getattr(getattr(mod, forbidden), "__module__", None) == mod.__name__
        )
        assert not defined_locally, f"{demo} defines duplicate helper {forbidden}()"


@pytest.mark.parametrize(
    "module_name",
    [
        "demos.03_ik_goal_meshcat",
        "demos.00_start_here",
        "demos.05_planners_meshcat",
    ],
)
def test_scene_collision_shapes_equal_drawn_shapes(module_name):
    """Acceptance criterion (#41): every obstacle drawn in a demo equals its collision shape."""
    mod = _import_demo(module_name)
    assert hasattr(mod, "SCENE"), f"{module_name} must define SCENE"

    drawn = []

    class _RecorderViz:
        def add_box(self, center, size, color=None):
            drawn.append(("box", tuple(center), tuple(size)))
            return "box"

        def add_sphere(self, center, radius, color=None):
            drawn.append(("sphere", tuple(center), float(radius)))
            return "sphere"

        def add_cylinder(self, center, radius, height, color=None):
            drawn.append(("cylinder", tuple(center), float(radius), float(height)))
            return "cylinder"

    mod.SCENE.draw(_RecorderViz())
    collision_specs = []
    for shape in mod.SCENE.collision_shapes:
        if isinstance(shape, Box):
            collision_specs.append(("box", tuple(float(v) for v in shape.center), tuple(float(v) for v in shape.size)))
        elif isinstance(shape, Sphere):
            collision_specs.append(("sphere", tuple(float(v) for v in shape.center), float(shape.radius)))
        elif isinstance(shape, Cylinder):
            collision_specs.append(
                ("cylinder", tuple(float(v) for v in shape.center), float(shape.radius), float(shape.height))
            )

    assert len(drawn) == len(mod.SCENE.collision_shapes) > 0
    assert drawn == collision_specs


@pytest.mark.ompl
def test_demo08_obstacles_wired_and_collision_free():
    """Demo 03 (IK goal) drawn obstacles must match its collision shapes and yield a valid path."""
    from core.path_smoothing import smooth_path
    from core.pose_utils import IKSolver
    from core.robot_model import UR5RobotModel
    from core.state_space import JointStateSpace
    from planners import OMPLPlanner

    mod = _import_demo("demos.03_ik_goal_meshcat")
    shapes = mod.SCENE.collision_shapes
    assert any(isinstance(s, Box) for s in shapes)
    assert any(isinstance(s, Sphere) for s in shapes)

    robot = UR5RobotModel()
    mod.SCENE.apply_collision(robot)
    space = JointStateSpace(robot)

    q_start = next(q for q in mod.SAFE_START_CONFIGS if not robot.in_collision(q))
    T_goal = np.eye(4)
    T_goal[:3, 3] = np.array([0.4, 0.3, 0.5])
    q_goal = IKSolver(robot).solve(
        T_goal, reference_q=q_start, collision_check=robot.in_collision
    )
    assert q_goal is not None and not robot.in_collision(q_goal)

    path = OMPLPlanner(space, "RRT-Connect", seed=42).plan(q_start, q_goal, timeout=10.0)
    assert path is not None and len(path) >= 2
    smoothed = smooth_path(
        path,
        collision_check=robot.in_collision,
        shortcut_iterations=50,
        joint_limits=robot.joint_limits(),
    )
    assert not any(robot.in_collision(q) for q in smoothed)


@pytest.mark.parametrize(
    "module_name",
    [
        "demos.00_start_here",
        "demos.05_planners_meshcat",
    ],
)
def test_meshcat_demos_use_dynamic_visualizer_url(module_name):
    """Demos 00_start_here and 05_planners_meshcat must print viz.url rather than a hard-coded localhost:7000 URL."""
    mod = _import_demo(module_name)
    src = inspect.getsource(mod.main)
    assert "viz.url" in src
    assert "localhost:7000" not in src


def test_robot_visualizer_uses_robot_link_positions():
    """RobotVisualizer delegates FK to robot.link_positions(q) rather than separate DH math."""
    from core.robot_model import UR5RobotModel
    from visualization.robot_visualizer import RobotVisualizer

    robot = UR5RobotModel()
    viz = RobotVisualizer(robot, base_position=(0.1, -0.2, 0.3))
    q = np.array([0.2, -0.8, 0.6, -0.5, 0.4, 0.1])
    assert np.allclose(viz.compute_joint_positions(q), robot.link_positions(q) + np.array([0.1, -0.2, 0.3]))
