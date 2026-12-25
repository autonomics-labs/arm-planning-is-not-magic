"""Informed RRT* (planners/informed.py, chapter 13): the sampler against its definition, the planner against
rrt_star, and a check that rrt_star's default run is unchanged by the opt-in keywords.
"""

import importlib

import numpy as np
import pytest

from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import (
    compute_path_length,
    ellipsoid_volume_ratio,
    informed_rrt_star,
    informed_sample,
    rrt_star,
)
from planners.informed import _rotation_to_axis

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

demo00 = importlib.import_module("demos.00_start_here")


def _one_turn_space():
    """Demo 00's scene with every joint limited to one turn, [-pi, pi]: the first path arrives in well under a second."""

    class OneTurn(UR5RobotModel):
        def joint_limits(self):
            lo, hi = super().joint_limits()
            return np.maximum(lo, -np.pi), np.minimum(hi, np.pi)

    robot = OneTurn(collision_manager=None)
    demo00.SCENE.apply_collision(robot)
    return robot, JointStateSpace(robot)


@pytest.fixture(scope="module")
def one_turn():
    return _one_turn_space()


# --- the sampler -----------------------------------------------------------------------------------------------

@given(
    n=st.integers(2, 6),
    seed=st.integers(0, 10_000),
    stretch=st.floats(1.0, 5.0),
)
@settings(max_examples=60, deadline=None)
def test_informed_samples_satisfy_the_focal_sum(n, seed, stretch):
    rng = np.random.default_rng(seed)
    q_s, q_g = rng.uniform(-2, 2, n), rng.uniform(-2, 2, n)
    c_best = stretch * np.linalg.norm(q_g - q_s)
    for _ in range(20):
        x = informed_sample(q_s, q_g, c_best, rng)
        assert np.linalg.norm(x - q_s) + np.linalg.norm(x - q_g) <= c_best + 1e-9


def test_rotation_sends_the_first_axis_to_the_goal_direction():
    axis = np.array([1.0, 2.0, -2.0, 0.5]) / np.linalg.norm([1.0, 2.0, -2.0, 0.5])
    rot = _rotation_to_axis(axis)
    np.testing.assert_allclose(rot @ np.eye(4)[0], axis, atol=1e-12)
    np.testing.assert_allclose(rot @ rot.T, np.eye(4), atol=1e-12)


def test_ellipsoid_volume_formula_matches_monte_carlo_in_2d():
    q_s, q_g, c_best = np.array([0.0, 0.0]), np.array([1.0, 0.0]), 1.6
    lower, upper = np.array([-2.0, -2.0]), np.array([3.0, 2.0])  # contains the whole ellipse
    rng = np.random.default_rng(0)
    pts = rng.uniform(lower, upper, size=(200_000, 2))
    inside = np.linalg.norm(pts - q_s, axis=1) + np.linalg.norm(pts - q_g, axis=1) <= c_best
    assert ellipsoid_volume_ratio(q_s, q_g, c_best, lower, upper) == pytest.approx(inside.mean(), rel=0.02)


def test_samples_fill_the_ellipsoid_uniformly_in_2d():
    q_s, q_g, c_best = np.array([0.0, 0.0]), np.array([2.0, 1.0]), 3.5
    rng = np.random.default_rng(1)
    pts = np.array([informed_sample(q_s, q_g, c_best, rng) for _ in range(4000)])
    np.testing.assert_allclose(pts.mean(axis=0), (q_s + q_g) / 2, atol=0.08)
    # In the ellipse's own frame the points are uniform in the unit disc: a quarter lie within half its radius.
    c_min = np.linalg.norm(q_g - q_s)
    radii = np.array([c_best / 2, np.sqrt(c_best**2 - c_min**2) / 2])
    local = (pts - (q_s + q_g) / 2) @ _rotation_to_axis((q_g - q_s) / c_min) / radii
    assert np.mean(np.linalg.norm(local, axis=1) <= 0.5) == pytest.approx(0.25, abs=0.03)


def test_a_cost_equal_to_the_straight_line_gives_points_on_the_segment():
    q_s, q_g = np.array([0.0, 0.0, 0.0]), np.array([1.0, 2.0, 2.0])
    rng = np.random.default_rng(2)
    for _ in range(20):
        x = informed_sample(q_s, q_g, np.linalg.norm(q_g - q_s), rng)
        assert np.all(np.isfinite(x))
        assert np.linalg.norm(x - q_s) + np.linalg.norm(x - q_g) == pytest.approx(3.0, abs=1e-9)


def test_informed_sample_does_not_modify_its_inputs():
    q_s, q_g = np.array([0.0, 0.0]), np.array([1.0, 1.0])
    informed_sample(q_s, q_g, 3.0, np.random.default_rng(0))
    np.testing.assert_array_equal(q_s, [0.0, 0.0])
    np.testing.assert_array_equal(q_g, [1.0, 1.0])


# --- the planner -----------------------------------------------------------------------------------------------

def test_informed_rrt_star_keeps_improving_and_returns_a_free_path(one_turn):
    robot, space = one_turn
    path, stats = informed_rrt_star(space, demo00.Q_START, demo00.Q_GOAL, seed=1, max_iters=3000, timeout=60)
    assert path is not None
    costs = [h[3] for h in stats["history"]]
    assert len(costs) >= 2 and all(a > b for a, b in zip(costs, costs[1:])), "history must be strictly decreasing"
    assert compute_path_length(path) == pytest.approx(costs[-1], rel=1e-9)
    np.testing.assert_allclose(path[0], demo00.Q_START)
    np.testing.assert_allclose(path[-1], demo00.Q_GOAL)
    for a, b in zip(path[:-1], path[1:]):
        assert all(space.is_valid(q) for q in space.discretize(a, b, 0.01))


def test_same_seed_gives_the_same_first_path_with_and_without_informed_sampling(one_turn):
    _, space = one_turn
    first = {}
    for informed in (True, False):
        _, stats = informed_rrt_star(
            space, demo00.Q_START, demo00.Q_GOAL, seed=2, max_iters=400, timeout=60, informed=informed
        )
        first[informed] = stats["history"][0]
    assert first[True][1:] == first[False][1:], "the RNG streams only diverge after the first path"


def test_seeded_informed_runs_are_deterministic(one_turn):
    _, space = one_turn
    runs = [informed_rrt_star(space, demo00.Q_START, demo00.Q_GOAL, seed=3, max_iters=1500, timeout=60) for _ in "ab"]
    assert np.allclose(np.vstack(runs[0][0]), np.vstack(runs[1][0]))
    assert [h[1:] for h in runs[0][1]["history"]] == [h[1:] for h in runs[1][1]["history"]]


def test_informed_sampling_beats_uniform_sampling_at_the_same_iteration_budget(one_turn):
    _, space = one_turn
    final = {True: [], False: []}
    for informed in (True, False):
        for seed in (1, 2, 3):
            _, stats = informed_rrt_star(
                space, demo00.Q_START, demo00.Q_GOAL, seed=seed, max_iters=2000, timeout=120, informed=informed
            )
            final[informed].append(stats["history"][-1][3])
    # Measured: informed 4.54 / 3.84 / 4.36 rad against uniform 5.81 / 6.09 / 6.24.
    assert all(a < b - 0.5 for a, b in zip(final[True], final[False])), final


# --- rrt_star itself --------------------------------------------------------------------------------------------

def test_rrt_star_default_run_is_unchanged_by_the_opt_in_keywords(one_turn):
    """Passing the defaults explicitly must not change a draw, a check or a key."""
    _, space = one_turn
    plain, s_plain = rrt_star(space, demo00.Q_START, demo00.Q_GOAL, seed=1, max_iters=6000, timeout=120)
    explicit, s_explicit = rrt_star(
        space, demo00.Q_START, demo00.Q_GOAL, seed=1, max_iters=6000, timeout=120,
        max_neighbors=5, anytime=False, sampler=None,
    )
    assert np.array_equal(np.vstack(plain), np.vstack(explicit))
    for key in ("iterations", "collision_checks", "nodes"):
        assert s_plain[key] == s_explicit[key]
    assert "history" not in s_plain and "history" not in s_explicit


def test_rrt_star_stops_after_its_first_path_unless_anytime(one_turn):
    _, space = one_turn
    _, stopped = rrt_star(space, demo00.Q_START, demo00.Q_GOAL, seed=1, max_iters=6000, timeout=120)
    _, going = rrt_star(space, demo00.Q_START, demo00.Q_GOAL, seed=1, max_iters=6000, timeout=120, anytime=True)
    assert stopped["iterations"] < 6000 <= going["iterations"]
