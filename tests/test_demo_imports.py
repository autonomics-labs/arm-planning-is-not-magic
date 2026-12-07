"""
Smoke tests for demo scripts — verify they import cleanly and define main().

These tests catch:
- Wrong API calls (wrong kwargs, renamed methods, missing args)
- Missing imports
- Syntax errors

We do NOT run main() since demos are interactive. We import the module
with heavy deps (OMPL, meshcat, pybullet) mocked out.

Implementation note on ruckig:
  ruckig is a C extension. C extensions cannot be safely evicted from
  sys.modules and re-imported in the same process (CPython aborts on the
  second PyInit call). We therefore mock ruckig *before* any demo imports
  it, and never evict the mock. All other local packages (demos, planners,
  parameterization, core) are evicted and freshly imported per test so that
  cross-test state pollution is avoided.
"""
import importlib
import sys
import types
from unittest.mock import MagicMock

import pytest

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
    # Ruckig classes accessed by RuckigTimeParameterizer
    mock.Ruckig = MagicMock()
    mock.InputParameter = MagicMock()
    mock.OutputParameter = MagicMock()
    mock.Result = MagicMock()
    mock.Result.Working = MagicMock()
    return mock


# ---------------------------------------------------------------------------
# Module eviction and demo import helper
# ---------------------------------------------------------------------------

# Evict local pure-Python demo/visualization modules so mocks don't leak into
# later tests, while never evicting C-extension-backed packages (numpy, scipy,
# toppra, ruckig, ompl).
_EVICT_PREFIXES = ("demos", "visualization")


def _evict_modules(prefixes=_EVICT_PREFIXES):
    """Remove matching local modules from sys.modules so mocks don't persist."""
    to_remove = [
        key for key in list(sys.modules)
        if any(key == p or key.startswith(p + ".") for p in prefixes)
    ]
    for key in to_remove:
        del sys.modules[key]


def _import_demo(module_name: str):
    """Import a demo module with heavy deps mocked. Returns the module.

    Only the mocked module keys are swapped in sys.modules (not patch.dict over
    all of sys.modules), so transitive C extensions like scipy/numpy.fft/toppra
    are never evicted and reloaded.
    """
    _evict_modules()

    mocks = {
        "meshcat": _make_meshcat_mock(),
        "meshcat.geometry": MagicMock(),
        "meshcat.transformations": MagicMock(),
        "yourdfpy": MagicMock(),
        "pybullet": MagicMock(),
        "pybullet_data": MagicMock(),
        "ruckig": _make_ruckig_mock(),
    }
    evict_after = list(_EVICT_PREFIXES)
    try:
        import ompl  # noqa: F401
    except ImportError:
        mocks.update({
            "ompl": _make_ompl_mock(),
            "ompl.base": MagicMock(),
            "ompl.geometric": MagicMock(),
            "ompl.util": MagicMock(),
        })
        evict_after.append("planners")

    saved = {k: sys.modules[k] for k in mocks if k in sys.modules}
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
    return mod


# ---------------------------------------------------------------------------
# Demo list
# ---------------------------------------------------------------------------

DEMOS = [
    "demos.01_plan_and_time",
    "demos.02_toppra_vs_ruckig",
    "demos.03_compare_planners",
    "demos.04_collision_demo",
    "demos.05_visualization_demo",
    "demos.06_pybullet_visualization",
    "demos.07_multi_planner_visualization",
    "demos.08_meshcat_visualization",
    "demos.09_meshcat_collision_planning",
    "demos.10_meshcat_multi_planner",
]


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("demo", DEMOS)
def test_demo_imports_cleanly(demo):
    """Each demo must import without errors when heavy deps are mocked."""
    mod = _import_demo(demo)
    assert mod is not None


@pytest.mark.parametrize("demo", DEMOS)
def test_demo_has_main(demo):
    """Each demo must define a main() function."""
    mod = _import_demo(demo)
    assert hasattr(mod, "main"), f"{demo} must define main()"
    assert callable(mod.main), f"{demo}.main must be callable"


@pytest.mark.ompl
def test_demo08_obstacles_wired_and_collision_free():
    """Demo 08 drawn obstacles must match its collision shapes and yield a valid path."""
    import numpy as np

    from core.collision_manager import Box, ShapeCollisionManager, Sphere
    from core.path_smoothing import smooth_path
    from core.pose_utils import IKSolver
    from core.robot_model import UR5RobotModel
    from core.state_space import JointStateSpace
    from planners import OMPLPlanner

    mod = _import_demo("demos.08_meshcat_visualization")
    assert hasattr(mod, "OBSTACLES") and len(mod.OBSTACLES) == 2

    shapes = [obs["collision"] for obs in mod.OBSTACLES]
    assert any(isinstance(s, Box) for s in shapes)
    assert any(isinstance(s, Sphere) for s in shapes)

    robot = UR5RobotModel(use_opw=True)
    robot.set_collision_manager(ShapeCollisionManager(robot, shapes=shapes))
    space = JointStateSpace(robot)

    q_start = next(q for q in mod.SAFE_START_CONFIGS if not robot.in_collision(q))
    T_goal = np.eye(4)
    T_goal[:3, 3] = np.array([0.4, 0.3, 0.5])
    q_goal = IKSolver(robot, robot._opw_kinematics).solve(
        T_goal, reference_q=q_start, collision_check=robot.in_collision
    )
    assert q_goal is not None and not robot.in_collision(q_goal)

    path = OMPLPlanner(space, "RRT-Connect", seed=42).plan(q_start, q_goal, timeout=10.0)
    assert path is not None and len(path) >= 2
    smoothed = smooth_path(path, collision_check=robot.in_collision, shortcut_iterations=50)
    assert not any(robot.in_collision(q) for q in smoothed)


@pytest.mark.parametrize(
    "module_name",
    [
        "demos.09_meshcat_collision_planning",
        "demos.10_meshcat_multi_planner",
    ],
)
def test_meshcat_demos_use_dynamic_visualizer_url(module_name):
    """Demos 09 and 10 must print viz.url rather than a hard-coded localhost:7000 URL."""
    import inspect

    mod = _import_demo(module_name)
    src = inspect.getsource(mod.main)
    assert "viz.url" in src
    assert "localhost:7000" not in src
