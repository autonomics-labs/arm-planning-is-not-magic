"""STOMP (planners/stomp.py, chapter 14): the update rule on hand-made costs, then the planner against the checker."""

import importlib

import numpy as np
import pytest

from core.robot_model import UR5RobotModel
from planners.chomp import path_is_free, resample
from planners.stomp import StompPlanner, stomp, stomp_path, stomp_update

demo00 = importlib.import_module("demos.00_start_here")
ROBOT = UR5RobotModel()
CHECKER = demo00.SCENE.apply_collision(ROBOT)


def test_update_follows_the_cheapest_rollout():
    noise = np.array([[[1.0]], [[-1.0]], [[0.5]]])                      # (K=3, T=1, J=1)
    update = stomp_update(np.array([[0.0], [5.0], [9.0]]), noise, h=10.0)
    assert update[0, 0] > 0.9, "The cheapest rollout (noise +1) should dominate the update."


def test_equal_costs_average_the_noise_and_never_divide_by_zero():
    noise = np.random.default_rng(0).standard_normal((4, 6, 3))
    update = stomp_update(np.ones((4, 6)), noise)
    np.testing.assert_allclose(update, noise.mean(axis=0), atol=1e-12)
    assert np.all(np.isfinite(update))


def test_update_is_a_weighted_average_per_waypoint():
    rng = np.random.default_rng(1)
    costs, noise = rng.uniform(0, 3, (5, 7)), rng.standard_normal((5, 7, 2))
    update = stomp_update(costs, noise)
    assert np.all(np.abs(update) <= np.abs(noise).max(axis=0) + 1e-12), "A weighted average can't exceed the extremes."
    np.testing.assert_allclose(stomp_update(costs, 2 * noise), 2 * update, atol=1e-12)


def test_stomp_path_needs_no_gradient_and_is_repeatable_for_a_seed():
    """A cost with no gradient at all (1 inside a disk, 0 outside: a step) still moves the path out of the disk."""
    centre = np.array([0.5, 0.0])
    def cost(q):
        return (np.linalg.norm(q - centre, axis=1) < 0.15).astype(float)

    start, goal = np.array([0.0, 0.0]), np.array([1.0, 0.0])
    a, _ = stomp_path(cost, start, goal, waypoints=20, iterations=150, seed=3)
    b, _ = stomp_path(cost, start, goal, waypoints=20, iterations=150, seed=3)
    np.testing.assert_array_equal(a, b)
    np.testing.assert_array_equal(a[0], start)
    np.testing.assert_array_equal(a[-1], goal)
    assert cost(a).sum() == 0.0, "The path should have left the disk."


@pytest.mark.slow
@pytest.mark.timeout(300)      # about 2 s here, but CI has taken 10 times as long
def test_demo00_solved_with_fixed_ends_and_the_checker_agrees():
    result = stomp(CHECKER, demo00.Q_START, demo00.Q_GOAL, seed=0)
    np.testing.assert_array_equal(result.path[0], demo00.Q_START)
    np.testing.assert_array_equal(result.path[-1], demo00.Q_GOAL)
    assert result.collision_free == path_is_free(CHECKER, result.path, 0.01)
    assert result.collision_free
    assert result.cost_history[-1] < result.cost_history[0]
    lower, upper = ROBOT.joint_limits()
    assert np.all(result.path >= lower) and np.all(result.path <= upper)


def test_success_is_only_claimed_when_the_checker_agrees():
    """Three waypoints: the middle one may be clear while its segments cut through, and STOMP must say so."""
    result = stomp(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=3, iterations=30)
    assert result.collision_free == path_is_free(CHECKER, result.path, 0.01)
    assert StompPlanner(CHECKER, waypoints=3, iterations=30).plan(demo00.Q_START, demo00.Q_GOAL) is None \
        or result.collision_free


def test_too_few_waypoints_is_a_clear_error_not_a_crash():
    with pytest.raises(ValueError, match="at least 3 waypoints"):
        stomp(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=2)


@pytest.mark.slow
@pytest.mark.timeout(300)      # about 2 s here, but CI has taken 10 times as long
def test_stomp_plans_with_a_cost_that_has_no_gradient():
    """The checker's yes/no answer is a flat cost everywhere: no gradient, so CHOMP can't use it. STOMP can."""
    def hits(waypoints):
        return np.array([float(CHECKER.in_collision(q)) for q in waypoints])

    # Fast settings (20 waypoints, 60 iterations): each waypoint costs a collision check, and CI is several times slower.
    # At these settings a seed may leave a graze, so the claim is about the trend, and holds for each of three seeds.
    def colliding_share(path):
        return hits(resample(path, 200)).mean()

    line = np.array([demo00.Q_START, demo00.Q_GOAL])
    for seed in range(3):
        path, history = stomp_path(hits, demo00.Q_START, demo00.Q_GOAL, waypoints=20, iterations=60, seed=seed)
        assert history[0] > history[-1], "STOMP should reduce the number of colliding waypoints."
        assert colliding_share(path) < 0.3 * colliding_share(line), f"seed {seed}: most of the straight line's hits should be gone."
