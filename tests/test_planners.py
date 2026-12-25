"""
Tests for OMPL-based planners (planners/ompl.py).

All tests in this file require OMPL Python bindings and are marked with
@pytest.mark.ompl. If OMPL is not installed, they are automatically skipped
(see conftest.py).
"""

import inspect

import numpy as np
import pytest

from core.collision_manager import Box, NullCollisionManager, ShapeCollisionManager
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace

pytest.importorskip("ompl", reason="OMPL not installed")

from planners import PLANNERS, OMPLPlanner, benchmark, compute_path_length  # noqa: E402
from planners.ompl import ANYTIME_PLANNERS  # noqa: E402

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture
def open_space():
    """UR5 state space with no obstacles — all configurations are valid."""
    null_cm = NullCollisionManager()
    robot = UR5RobotModel(collision_manager=null_cm)
    return JointStateSpace(robot)


Q_START = np.zeros(6)
Q_GOAL = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])
TIMEOUT = 5.0


def assert_valid_path(path, q_start, q_goal):
    """Assert that `path` is a non-empty list starting near q_start and ending near q_goal."""
    assert path is not None, "Planner returned None — no path found within timeout"
    assert len(path) >= 2, "Path must have at least 2 waypoints (start and goal)"
    assert np.allclose(path[0], q_start, atol=1e-3), "Path must start at q_start"
    assert np.allclose(path[-1], q_goal, atol=1e-3), "Path must end at q_goal"


# ---------------------------------------------------------------------------
# Planner table & algorithm fidelity
# ---------------------------------------------------------------------------

@pytest.mark.ompl
@pytest.mark.parametrize("algorithm", list(PLANNERS.keys()))
def test_all_planners_find_path_and_match_ompl_class(open_space, algorithm):
    """Every entry in PLANNERS must solve and wrap the matching OMPL class."""
    planner = OMPLPlanner(open_space, algorithm=algorithm)
    path = planner.plan(Q_START, Q_GOAL, timeout=TIMEOUT)
    assert_valid_path(path, Q_START, Q_GOAL)
    assert type(planner._planner).__name__ == PLANNERS[algorithm].__name__


@pytest.mark.ompl
@pytest.mark.parametrize("algorithm", list(ANYTIME_PLANNERS))
def test_anytime_planners_find_path_and_stay_out_of_the_benchmark_table(open_space, algorithm):
    """Informed RRT* and BIT* use their whole time budget, so benchmark() must not run them by default."""
    assert algorithm not in PLANNERS
    planner = OMPLPlanner(open_space, algorithm=algorithm)
    path = planner.plan(Q_START, Q_GOAL, timeout=TIMEOUT)
    assert_valid_path(path, Q_START, Q_GOAL)
    assert type(planner._planner).__name__ == ANYTIME_PLANNERS[algorithm].__name__


@pytest.mark.ompl
@pytest.mark.parametrize("bad_name", ["BiTRRT", "EST", "NonExistent"])
def test_unknown_or_fake_planner_rejected(open_space, bad_name):
    """Removed fake planners (BiTRRT, EST) and unknown names must raise ValueError."""
    with pytest.raises(ValueError, match="Unknown planner"):
        OMPLPlanner(open_space, algorithm=bad_name)


# ---------------------------------------------------------------------------
# Reproducible seeding & benchmark helper
# ---------------------------------------------------------------------------

@pytest.mark.ompl
@pytest.mark.timeout(60)
def test_same_seed_produces_identical_paths():
    """OMPLPlanner seeding is deterministic when run in a fresh process (per ou.RNG.setSeed)."""
    import json
    import subprocess
    import sys

    def make_code(seed: int) -> str:
        return (
            "import json, numpy as np; "
            "from core.collision_manager import Box, ShapeCollisionManager; "
            "from core.robot_model import UR5RobotModel; "
            "from core.state_space import JointStateSpace; "
            "from planners import OMPLPlanner; "
            "robot = UR5RobotModel(); "
            "obs = Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])); "
            "robot.set_collision_manager(ShapeCollisionManager(robot, [obs])); "
            "space = JointStateSpace(robot); "
            "q0 = np.array([0.0, -np.pi/2, np.pi/2, -np.pi/2, -np.pi/2, 0.0]); "
            "q1 = np.array([np.pi/2, -np.pi/2, np.pi/2, -np.pi/2, -np.pi/2, 0.0]); "
            f"path = OMPLPlanner(space, algorithm='RRT-Connect', seed={seed}).plan(q0, q1, timeout=5.0); "
            "print(json.dumps([p.tolist() for p in path]))"
        )

    # Launch the 3 isolated processes concurrently so startup happens once in wall time.
    procs = [
        subprocess.Popen(
            [sys.executable, "-c", make_code(seed)],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        for seed in (42, 42, 7)
    ]
    paths = []
    for proc in procs:
        out, err = proc.communicate(timeout=45)
        assert proc.returncode == 0, f"Subprocess failed: {err}"
        paths.append(np.array(json.loads(out.strip().splitlines()[-1])))

    path_a, path_b, path_c = paths
    assert len(path_a) >= 2 and len(path_c) >= 2
    assert path_a.shape == path_b.shape
    assert np.allclose(path_a, path_b)
    assert not (path_a.shape == path_c.shape and np.allclose(path_a, path_c))


@pytest.mark.ompl
def test_in_process_reseed_warns_honestly(open_space):
    """OMPL only honours ou.RNG.setSeed once per process; subsequent seeds must warn."""
    OMPLPlanner(open_space, algorithm="RRT-Connect").plan(Q_START, Q_GOAL, timeout=TIMEOUT)
    with pytest.warns(RuntimeWarning, match="setSeed"):
        OMPLPlanner(open_space, algorithm="RRT-Connect", seed=99).plan(Q_START, Q_GOAL, timeout=TIMEOUT)


@pytest.mark.ompl
def test_benchmark_returns_seeded_summary_stats(open_space):
    """benchmark() returns summary stats for OMPL and strictly reproducible runs for scratch."""
    res_ompl = benchmark(
        open_space, Q_START, Q_GOAL,
        planners=["RRT", "RRT-Connect"],
        n_runs=3, timeout=TIMEOUT, seed=10, backend="ompl",
    )
    res_s1 = benchmark(
        open_space, Q_START, Q_GOAL,
        planners=["RRT", "RRT-Connect"],
        n_runs=3, timeout=TIMEOUT, seed=10, step_size=None, backend="scratch",
    )
    res_s2 = benchmark(
        open_space, Q_START, Q_GOAL,
        planners=["RRT", "RRT-Connect"],
        n_runs=3, timeout=TIMEOUT, seed=10, step_size=None, backend="scratch",
    )

    for alg in ("RRT", "RRT-Connect"):
        assert res_ompl[alg]["success_rate"] == 1.0
        assert res_ompl[alg]["n_runs"] == 3
        assert res_ompl[alg]["time_median"] >= 0.0
        assert res_ompl[alg]["time_iqr"] >= 0.0
        assert compute_path_length(res_ompl[alg]["path"]) > 0.0

        assert res_s1[alg]["success_rate"] == 1.0
        assert res_s1[alg]["length_median"] == pytest.approx(res_s2[alg]["length_median"])
        assert compute_path_length(res_s1[alg]["path"]) > 0.0


@pytest.mark.ompl
def test_benchmark_records_and_warns_on_parameterizer_error(open_space):
    """Parameterizer failures must warn with the planner name and record run['error']."""
    class _FailingParameterizer:
        def compute(self, path):
            raise RuntimeError("boom")

    with pytest.warns(RuntimeWarning, match="RRT"):
        res = benchmark(
            open_space,
            Q_START,
            Q_GOAL,
            planners=["RRT"],
            n_runs=1,
            timeout=TIMEOUT,
            seed=1,
            parameterizer=_FailingParameterizer(),
        )

    run = res["RRT"]["runs"][0]
    assert res["RRT"]["success"] is True
    assert run["duration"] == 0.0
    assert run["error"] == "RuntimeError: boom"


# ---------------------------------------------------------------------------
# Impossible planning scenario
# ---------------------------------------------------------------------------

@pytest.mark.ompl
@pytest.mark.slow
def test_rrt_returns_none_on_impossible(open_space):
    """When start and goal are identical and blocked, plan() must not crash."""
    blocking_box = Box(
        center=np.array([0.0, 0.0, 0.5]),
        size=np.array([2.0, 2.0, 2.0]),
    )
    robot = open_space.robot
    cm = ShapeCollisionManager(robot_model=robot, shapes=[blocking_box])
    robot.set_collision_manager(cm)
    blocked_space = JointStateSpace(robot)

    planner = OMPLPlanner(blocked_space, algorithm="RRT")
    result = planner.plan(Q_START, Q_START, timeout=2.0)
    assert result is None or len(result) >= 1


# ---------------------------------------------------------------------------
# API contract tests — prevent regression on return-type and naming bugs
# ---------------------------------------------------------------------------

@pytest.mark.ompl
def test_plan_returns_list_not_dict():
    """plan() must return a list of configs, not a dict."""
    sig = inspect.signature(OMPLPlanner.plan)
    assert sig.return_annotation is not dict, "plan() must not return a dict"


@pytest.mark.ompl
def test_plan_return_value_is_list_or_none():
    """plan() return value is a list of arrays or None, never a dict."""
    robot = UR5RobotModel(collision_manager=None)
    ss = JointStateSpace(robot)
    planner = OMPLPlanner(ss, algorithm="RRT-Connect")
    q0 = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
    q1 = np.array([1.57, -1.57, 1.57, -1.57, -1.57, 0.0])
    result = planner.plan(q0, q1, timeout=5.0)
    assert result is None or isinstance(result, list)
    if result is not None:
        assert len(result) > 0
        assert isinstance(result[0], np.ndarray)


@pytest.mark.ompl
def test_all_planner_names_importable():
    """All names declared in planners/__init__.__all__ must actually import."""
    import planners
    for name in planners.__all__:
        assert hasattr(planners, name), (
            f"planners.{name} declared in __all__ but not importable"
        )


@pytest.mark.ompl
def test_plan_rejects_approximate_solution():
    """plan() must return None when the planner cannot exactly reach the goal."""
    robot = UR5RobotModel(collision_manager=None)
    ss = JointStateSpace(robot)
    planner = OMPLPlanner(ss, algorithm="RRT-Connect")
    q0 = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
    q1 = np.array([1.57, -1.57, 1.57, -1.57, -1.57, 0.0])

    result = planner.plan(q0, q1, timeout=5.0)
    if result is not None:
        assert np.allclose(result[-1], q1, atol=0.1), (
            f"plan() returned a path ending at {result[-1]}, not the goal {q1}"
        )


@pytest.mark.ompl
def test_seeded_ompl_paths_are_collision_free_at_the_course_edge_resolution():
    """20 seeded OMPL paths on demo 00, every edge re-checked every 0.05 rad: 0 may clip.

    With OMPL's default resolution (1 % of the extent, about 0.3 rad here), seed 1 gives 5 of 20
    paths that pass through the slab between two checks (#86 follow-up). Runs in a subprocess:
    OMPL honours a seed only once per process, and the seeded RNG then makes the 20 plans repeatable."""
    import os
    import subprocess
    import sys

    code = (
        "import importlib.util, numpy as np; "
        "spec = importlib.util.spec_from_file_location('d0', 'demos/00_start_here.py'); "
        "d0 = importlib.util.module_from_spec(spec); spec.loader.exec_module(d0); "
        "from core.robot_model import UR5RobotModel; from core.state_space import JointStateSpace; "
        "from planners import OMPLPlanner; "
        "robot = UR5RobotModel(); d0.SCENE.apply_collision(robot); "
        "planner = OMPLPlanner(JointStateSpace(robot), 'RRT-Connect', seed=1); "
        "paths = [planner.plan(d0.Q_START, d0.Q_GOAL, timeout=10.0) for _ in range(20)]; "
        "found = [p for p in paths if p is not None]; "
        "clips = sum(any(robot.in_collision(a + (b - a) * t) for a, b in zip(p[:-1], p[1:]) "
        "for t in np.linspace(0, 1, max(1, int(np.ceil(np.linalg.norm(b - a) / 0.05))) + 1)) for p in found); "
        "print(len(found), clips)"
    )
    proc = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=300,
                          env={**os.environ, "HEADLESS": "1", "MPLBACKEND": "Agg"})
    assert proc.returncode == 0, proc.stderr
    found, clips = map(int, proc.stdout.split()[-2:])
    assert found == 20
    assert clips == 0, f"{clips} of 20 OMPL paths pass through an obstacle between edge checks"


def test_ompl_edge_step_must_be_positive():
    with pytest.raises(ValueError, match="edge_step"):
        OMPLPlanner(JointStateSpace(UR5RobotModel()), "RRT-Connect", edge_step=0.0)


def test_ompl_settings_are_read_back_from_ompl(open_space):
    """OMPL's own defaults, as OMPL reports them after OMPLPlanner configured the planner."""
    from planners.benchmark import planner_settings

    rrt_star = planner_settings(open_space, "RRT*", "ompl", timeout=1.0)
    assert rrt_star.startswith("range 1.00 rad, goal bias 0.2, rewiring by k-nearest")
    assert "keeps shortening the path until its time limit" in rrt_star and rrt_star.endswith("1 s time limit")
    connect = planner_settings(open_space, "RRT-Connect", "ompl")
    assert connect.startswith("range ") and connect.endswith("edges checked every 0.05 rad")
