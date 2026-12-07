"""Checks for exercises/a1_trajectory_optimization.py"""

import importlib

import numpy as np
import pytest

import planners.chomp as chomp_module
from core.robot_model import UR5RobotModel
from exercises import load

ex = load("A1")
EPS = 0.05
C = np.linspace(-0.2, 0.2, 401)


def test_free_beyond_the_margin():
    cost, slope = ex.obstacle_cost(np.array([0.05, 0.06, 1.0]), EPS)
    np.testing.assert_allclose(cost, 0.0, atol=1e-15, err_msg="Clearance >= epsilon must cost nothing.")
    np.testing.assert_allclose(slope, 0.0, atol=1e-15, err_msg="...and must not push at all.")


def test_values_in_each_case():
    cost, _ = ex.obstacle_cost(np.array([0.025, 0.0, -0.1]), EPS)
    np.testing.assert_allclose(cost, [0.025 ** 2 / 0.1, EPS / 2, EPS / 2 + 0.1], rtol=1e-12,
                               err_msg="Expected (c - eps)^2 / (2 eps) inside the margin and eps/2 - c inside obstacles.")


def test_continuous_where_the_cases_meet():
    for c in (0.0, EPS):
        below, _ = ex.obstacle_cost(np.array([c - 1e-9]), EPS)
        above, _ = ex.obstacle_cost(np.array([c + 1e-9]), EPS)
        assert abs(below[0] - above[0]) < 1e-8, f"The cost jumps at c = {c}: a jump has no useful slope for CHOMP."


def test_slope_is_the_derivative():
    cost, slope = ex.obstacle_cost(C, EPS)
    h = 1e-7
    numeric = (ex.obstacle_cost(C + h, EPS)[0] - ex.obstacle_cost(C - h, EPS)[0]) / (2 * h)
    np.testing.assert_allclose(slope, numeric, atol=1e-5,
                               err_msg="slope must be d cost / d clearance (check each case's derivative).")
    assert cost.shape == slope.shape == C.shape, "Return one cost and one slope per clearance."


def test_your_cost_plans_demo_00(monkeypatch):
    """The real optimiser, with your cost: CHOMP must take demo 00's straight line out of collision."""
    def hinge(clearance, epsilon):
        return ex.obstacle_cost(clearance, epsilon)
    monkeypatch.setattr(chomp_module, "hinge_cost", hinge)
    demo00 = importlib.import_module("demos.00_start_here")
    checker = demo00.SCENE.apply_collision(UR5RobotModel())
    result = chomp_module.chomp(checker, demo00.Q_START, demo00.Q_GOAL, iterations=60)
    if not result.collision_free:
        pytest.fail("With your cost, CHOMP's path still collides: is the slope negative inside obstacles?")
