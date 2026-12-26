"""TrajOpt-lite (planners/trajopt.py, chapter 14): the swept clearance's Jacobian, then the planner against the checker."""

import importlib

import numpy as np
import pytest

from core.robot_model import UR5RobotModel
from planners.chomp import ObstacleCost, path_is_free, resample
from planners.trajopt import TrajOptPlanner, _sweep_rows, trajopt

demo00 = importlib.import_module("demos.00_start_here")
ROBOT = UR5RobotModel()
CHECKER = demo00.SCENE.apply_collision(ROBOT)


def test_sweep_jacobian_matches_finite_differences():
    """The swept point at fraction a moves (1 - a) of waypoint k's motion plus a of waypoint k+1's."""
    obstacles = ObstacleCost(CHECKER)
    path = resample(np.array([demo00.Q_START, demo00.Q_GOAL]), 6)[1:4]            # three waypoints inside the scene
    clearance, before, after = _sweep_rows(obstacles, path)
    h = 1e-6
    for waypoint, jac in ((0, before), (1, after)):                                # segment 0 depends on waypoints 0, 1
        for j in range(6):
            step = np.zeros_like(path)
            step[waypoint, j] = h
            numeric = (_sweep_rows(obstacles, path + step)[0][0] - _sweep_rows(obstacles, path - step)[0][0]) / (2 * h)
            np.testing.assert_allclose(jac[0, :, j], numeric, atol=1e-3,
                                       err_msg=f"Swept Jacobian disagrees with finite differences (waypoint {waypoint}, joint {j}).")
    assert clearance.shape == (2, len(obstacles.body.radius))


def test_demo00_solved_with_fixed_ends_and_the_checker_agrees():
    # 16 waypoints and 12 iterations (the defaults are 40 and 30): this test must stay far under CI's 30 s timeout.
    result = trajopt(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=16, iterations=12)
    np.testing.assert_array_equal(result.path[0], demo00.Q_START)
    np.testing.assert_array_equal(result.path[-1], demo00.Q_GOAL)
    assert result.collision_free and path_is_free(CHECKER, result.path, 0.01)
    assert float(np.linalg.norm(np.diff(result.path, axis=0), axis=1).sum()) < 3.0, "Shorter than a detour (straight line: 1.57 rad)."
    assert result.cost_history[-1] < 2e-3, "Every clearance should reach its margin (or the lowered one at the fixed ends)."
    lower, upper = ROBOT.joint_limits()
    assert np.all(result.path >= lower) and np.all(result.path <= upper)


def test_sweep_keeps_the_path_between_coarse_waypoints_clear():
    """A1's Break it 2 for TrajOpt: with 8 waypoints every waypoint can be clear while the segments cut the slab."""
    coarse = trajopt(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=8, sweep=False)
    swept = trajopt(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=8, sweep=True)
    assert not coarse.collision_free, "Without the sweep, 8 waypoints cut through (and the result must say so)."
    assert swept.collision_free and path_is_free(CHECKER, swept.path, 0.01)


def test_success_is_only_claimed_when_the_checker_agrees():
    result = trajopt(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=8, sweep=False)
    assert result.collision_free == path_is_free(CHECKER, result.path, 0.01)
    planner = TrajOptPlanner(CHECKER, waypoints=8, sweep=False)
    assert planner.plan(demo00.Q_START, demo00.Q_GOAL) is None
    assert planner.last_result is not None and not planner.last_result.collision_free


def test_too_few_waypoints_is_a_clear_error_not_a_crash():
    with pytest.raises(ValueError, match="at least 3 waypoints"):
        trajopt(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=2)
