"""Tests for from-scratch NumPy planners (planners/scratch.py).

These tests deliberately run WITHOUT @pytest.mark.ompl so they always execute
in the `pytest tests/ -m "not ompl"` suite.
"""

import numpy as np
import pytest

from core.collision_manager import Box, NullCollisionManager, ShapeCollisionManager, Sphere
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import (
    SCRATCH_PLANNERS,
    ScratchPlanner,
    compute_path_length,
    prm,
    rrt,
    rrt_connect,
    rrt_star,
)

# Demo 09 UR5 scene (floor + 3 obstacles blocking the direct 90-deg sweep)
DEMO09_START = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
DEMO09_GOAL = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])


def _make_demo09_space():
    robot = UR5RobotModel(collision_manager=None)
    cm = ShapeCollisionManager(
        robot,
        shapes=[
            Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])),
            Box(np.array([0.15, 0.38, 0.38]), np.array([0.06, 0.08, 0.55])),
            Sphere(np.array([0.3, 0.3, 0.42]), 0.07),
        ],
    )
    robot.set_collision_manager(cm)
    return JointStateSpace(robot)


def _assert_collision_free_path(space, path, q_start, q_goal, edge_step=0.05):
    assert path is not None and len(path) >= 2
    assert np.allclose(path[0], q_start)
    assert np.allclose(path[-1], q_goal)
    for a, b in zip(path[:-1], path[1:]):
        assert space.distance(a, b) > 1e-9, "Path must not contain duplicate consecutive waypoints"
        for q in space.discretize(a, b, edge_step):
            assert space.is_valid(q)


@pytest.mark.parametrize("name", list(SCRATCH_PLANNERS.keys()))
def test_all_scratch_planners_solve_open_space(name):
    robot = UR5RobotModel(collision_manager=NullCollisionManager())
    space = JointStateSpace(robot)
    q0 = np.zeros(6)
    q1 = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])

    planner = ScratchPlanner(space, algorithm=name, seed=42)
    path = planner.plan(q0, q1, timeout=5.0)
    _assert_collision_free_path(space, path, q0, q1)
    assert planner.collision_checks > 0
    assert planner.last_stats["nodes"] >= 2


@pytest.mark.parametrize("fn", [rrt, rrt_connect, rrt_star, prm])
def test_all_scratch_planners_solve_demo09_scene(fn):
    """Acceptance criterion: all 4 algorithms solve the Demo 09 UR5 scene without OMPL."""
    space = _make_demo09_space()
    path, stats = fn(space, DEMO09_START, DEMO09_GOAL, seed=7, timeout=15.0)
    _assert_collision_free_path(space, path, DEMO09_START, DEMO09_GOAL)
    assert stats["iterations"] >= 1
    assert stats["collision_checks"] > 0
    assert stats["nodes"] >= 2


@pytest.mark.parametrize("fn", [rrt, rrt_connect, rrt_star, prm])
def test_seeded_runs_are_deterministic(fn):
    space = _make_demo09_space()
    path_a, stats_a = fn(space, DEMO09_START, DEMO09_GOAL, seed=7, timeout=10.0)
    path_b, stats_b = fn(space, DEMO09_START, DEMO09_GOAL, seed=7, timeout=10.0)
    assert path_a is not None and path_b is not None
    assert len(path_a) == len(path_b)
    assert np.allclose(np.vstack(path_a), np.vstack(path_b))
    assert stats_a["collision_checks"] == stats_b["collision_checks"]


def test_on_event_hook_emits_lifecycle_events():
    space = _make_demo09_space()
    events = []

    path, _ = rrt_star(
        space,
        DEMO09_START,
        DEMO09_GOAL,
        seed=7,
        timeout=15.0,
        on_event=lambda kind, data: events.append((kind, data)),
    )
    assert path is not None
    kinds = {kind for kind, _ in events}
    assert "sample" in kinds
    assert "extend" in kinds
    assert "connect" in kinds
    # Rewiring should occur along a nontrivial path
    assert "rewire" in kinds


def test_sample_uniform_change_visibly_affects_planner():
    """Doc 01 Exercise 2: clamping lower[0] >= 0 blocks sampling on the negative base side."""
    robot = UR5RobotModel(collision_manager=None)
    # Obstacle at midpoint q[0]=-0.5 blocks the straight line between q0 and q_goal_left.
    cm = ShapeCollisionManager(robot, shapes=[Box(np.array([0.37, -0.20, 0.40]), np.array([0.15, 0.15, 0.40]))])
    robot.set_collision_manager(cm)
    space = JointStateSpace(robot)
    q0 = np.array([0.5, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    q_goal_left = np.array([-1.5, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    assert space.is_valid(q0) and space.is_valid(q_goal_left)

    sampled_unmodified = []
    path_ok, _ = prm(
        space, q0, q_goal_left, n_samples=120, seed=1,
        on_event=lambda k, d: sampled_unmodified.append(d["q"]) if k == "sample" else None,
    )
    assert path_ok is not None
    assert any(q[0] < 0.0 for q in sampled_unmodified)

    # Restrict sample_uniform to base joint >= 0 (mirroring doc 01 exercise)
    def positive_base_sample(rng=None):
        lower, upper = space.lower.copy(), space.upper
        lower[0] = max(lower[0], 0.0)
        return rng.uniform(lower, upper) if rng is not None else np.random.uniform(lower, upper)

    space.sample_uniform = positive_base_sample
    sampled_restricted = []
    rrt_connect(
        space, q0, q_goal_left, max_iters=50, seed=1,
        on_event=lambda k, d: sampled_restricted.append(d["q"]) if k == "sample" else None,
    )
    assert len(sampled_restricted) > 0
    assert all(q[0] >= 0.0 for q in sampled_restricted)


def test_impossible_problem_returns_none():
    """Invalid start or goal returns None cleanly with stats instead of raising."""
    robot = UR5RobotModel(collision_manager=None)
    cm = ShapeCollisionManager(robot, shapes=[Box(np.array([0.0, 0.0, 0.5]), np.array([2.0, 2.0, 2.0]))])
    robot.set_collision_manager(cm)
    space = JointStateSpace(robot)

    for fn in (rrt, rrt_connect, rrt_star, prm):
        path, stats = fn(space, DEMO09_START, DEMO09_GOAL, seed=1, timeout=1.0)
        assert path is None
        assert stats["collision_checks"] >= 1


def test_planners_package_imports_without_ompl():
    """Importing planners and running scratch benchmarks works even when ompl is absent."""
    import subprocess
    import sys

    code = (
        "import sys; sys.modules['ompl'] = None; "
        "import planners; "
        "assert 'ScratchPlanner' in planners.__all__ and 'OMPLPlanner' not in planners.__all__; "
        "from planners import rrt, rrt_connect, rrt_star, prm, benchmark"
    )
    subprocess.run([sys.executable, "-c", code], check=True, timeout=25)


def test_edge_step_and_counter_attributes():
    """Doc 04 §8 (edge resolution): finer edge_step increases collision checks."""
    space = _make_demo09_space()

    p_coarse = ScratchPlanner(space, "RRT-Connect", edge_step=0.25, seed=42)
    path_coarse = p_coarse.plan(DEMO09_START, DEMO09_GOAL, timeout=10.0)

    p_fine = ScratchPlanner(space, "RRT-Connect", edge_step=0.02, seed=42)
    path_fine = p_fine.plan(DEMO09_START, DEMO09_GOAL, timeout=10.0)

    assert path_coarse is not None and path_fine is not None
    assert p_fine.collision_checks > p_coarse.collision_checks
    assert compute_path_length(path_fine) > 0.0


def test_a_planner_comparison_prints_the_settings_each_planner_ran_with(capsys):
    """A ranking of planners only holds for the settings behind it, so every table that ranks them prints those."""
    from planners import benchmark, print_comparison_table
    from planners.benchmark import planner_settings

    space = JointStateSpace(UR5RobotModel(collision_manager=NullCollisionManager()))
    q0, q1 = np.zeros(6), np.full(6, 0.5)
    assert planner_settings(space, "RRT", "scratch") == (
        "step 2.50 rad, goal bias 0.2, at most 8000 iterations, edges checked every 0.1 rad")
    assert planner_settings(space, "RRT*", "scratch", max_iters=40000, timeout=2.0) == (
        "step 2.50 rad, goal bias 0.25, rewiring radius 3.25 rad, refines 50 iterations after its first path, "
        "at most 40000 iterations, edges checked every 0.1 rad, 2 s time limit")
    assert planner_settings(space, "PRM", "scratch").startswith("150 samples, 12 neighbours")
    results = benchmark(space, q0, q1, planners=["RRT-Connect"], n_runs=1, timeout=2.0, seed=1, step_size=0.3,
                        backend="scratch")
    print_comparison_table(results)
    out = capsys.readouterr().out
    assert "Settings (a ranking holds for these" in out
    assert "RRT-Connect: step 0.30 rad, at most 5000 iterations, edges checked every 0.1 rad, 2 s time limit" in out


def test_the_hero_says_what_its_planners_ran_with_and_that_its_ranking_is_one_seeds():
    """The README hero ranks four planners on one seed: its tool reports their settings, labels both planning and
    execution times, and summarizes the seed-by-seed race."""
    import importlib.util
    from pathlib import Path

    tool = Path(__file__).resolve().parents[1] / "tools" / "capture_readme_media.py"
    spec = importlib.util.spec_from_file_location("capture_readme_media", tool)
    capture = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(capture)
    space = JointStateSpace(UR5RobotModel(collision_manager=NullCollisionManager()))
    settings = capture.hero_settings(space)
    assert all(f"{name}: " in settings for name in capture.HERO_PLANNERS)
    assert "at most 40000 iterations" in settings and "rewiring radius 3.25 rad" in settings
    tool_src = tool.read_text(encoding="utf-8")
    assert "shortest motion on seed {HERO_SEED}" in tool_src     # the GIF's winner label
    assert "ranked by execution time" in tool_src
    assert '"planning "' in tool_src and '"execution "' in tool_src
    assert "raw {run['raw_length']" in tool_src                  # scoreboard and overlay show raw → smoothed
    readme = (tool.parents[1] / "README.md").read_text(encoding="utf-8")
    assert "shortest motion <em>on this seed</em>" in readme and "--hero-seeds 30" in readme
    assert "execution time" in readme and "planning time" in readme
    assert "shorter raw path than RRT" in readme and "7.53 vs 9.80 rad" in readme


def test_rrt_star_says_it_is_not_asymptotically_optimal_and_why():
    """The teaching RRT* caps its neighbours and stops refining soon after its first path, so it can't converge to the
    shortest path. Its docstring says so, and the caps it names are the ones the code uses."""
    import inspect

    from planners import scratch

    doc = inspect.getdoc(scratch.rrt_star)
    assert "not asymptotically optimal" in doc and "How far from optimal?" in doc
    assert inspect.signature(scratch.rrt_star).parameters["refine_iters"].default == 50 and "(50)" in doc
    assert inspect.signature(scratch.rrt_star).parameters["max_neighbors"].default == 5 and "at most 5 neighbours" in doc
