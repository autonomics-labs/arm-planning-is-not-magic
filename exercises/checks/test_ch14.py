"""Checks for exercises/ch14_optimization_planning.py"""

import importlib

import numpy as np
import pytest

import planners.stomp as stomp_module
from core.robot_model import UR5RobotModel
from exercises import class_seed, load

ex = load("14")


def test_cheapest_rollout_wins_when_h_is_large():
    costs = np.array([[3.0, 1.0], [1.0, 5.0], [2.0, 2.0]])
    noise = np.arange(3 * 2 * 1, dtype=float).reshape(3, 2, 1) + 1
    update = ex.stomp_update(costs, noise, h=1e4)
    np.testing.assert_allclose(update[:, 0], [noise[1, 0, 0], noise[0, 1, 0]], atol=1e-6,
                               err_msg="With a huge h, each waypoint should follow its cheapest rollout's noise.")


def test_weights_follow_the_formula():
    costs = np.array([[0.0], [1.0], [4.0]])
    noise = np.array([[[1.0, 0.0]], [[0.0, 1.0]], [[-1.0, -1.0]]])
    p = np.exp(-2.0 * costs[:, 0] / 4.0)
    p /= p.sum()
    expected = p[0] * noise[0, 0] + p[1] * noise[1, 0] + p[2] * noise[2, 0]
    np.testing.assert_allclose(ex.stomp_update(costs, noise, h=2.0)[0], expected, rtol=1e-12,
                               err_msg="Expected P = exp(-h (cost - min) / (max - min)), normalised, then sum P * noise.")


def test_each_waypoint_is_weighed_on_its_own():
    rng = np.random.default_rng(0)
    costs, noise = rng.random((5, 4)), rng.standard_normal((5, 4, 3))
    both = ex.stomp_update(costs, noise)
    for t in range(4):
        alone = ex.stomp_update(costs[:, t:t + 1], noise[:, t:t + 1])
        np.testing.assert_allclose(both[t], alone[0], rtol=1e-12,
                                   err_msg="min and max are taken over the K rollouts at one waypoint, not over all of them.")
    assert both.shape == (4, 3), "Return one update per waypoint and joint: shape (T, J)."


def test_equal_costs_average_the_noise_and_do_not_divide_by_zero():
    noise = np.array([[[2.0]], [[4.0]]])
    with np.errstate(all="raise"):
        update = ex.stomp_update(np.array([[1.0], [1.0]]), noise)
    np.testing.assert_allclose(update, [[3.0]], err_msg="Nothing to prefer: every rollout gets the same weight.")


def test_your_update_plans_demo_00(monkeypatch):
    """The real STOMP, with your update: it must take demo 00's straight line out of collision."""
    if class_seed():
        return      # no class-seeded input here: a class variant runs this once, in the public run (a skip would read as "waiting")
    monkeypatch.setattr(stomp_module, "stomp_update", ex.stomp_update)
    demo00 = importlib.import_module("demos.00_start_here")
    checker = demo00.SCENE.apply_collision(UR5RobotModel())
    result = stomp_module.stomp(checker, demo00.Q_START, demo00.Q_GOAL, seed=0)
    if not result.collision_free:
        pytest.fail("With your update, STOMP's path still collides: is the cheapest rollout the most likely one?")
