"""Regression tests for mandatory IK filtering and candidate selection."""

import numpy as np
import pytest

from core.pose_utils import IKSolver
from core.robot_model import UR5RobotModel


class CandidateSolver:
    def __init__(self, solutions):
        self.solutions = np.asarray(solutions, dtype=float)

    def inverse_kinematics(self, pose):
        return self.solutions

    def filter_joint_limits(self, solutions):
        lo, hi = UR5RobotModel().joint_limits()
        return [q for q in solutions if np.all(q >= lo) and np.all(q <= hi)]


def candidate(first_joint):
    q = np.zeros(6)
    q[0] = first_joint
    return q


def solver_for(solutions):
    return IKSolver(UR5RobotModel(), CandidateSolver(solutions))


def test_ik_returns_none_when_all_candidates_violate_limits():
    solver = solver_for([candidate(4.), candidate(-4.)])
    assert solver.solve(np.eye(4)) is None


def test_ik_returns_none_when_all_candidates_collide():
    solver = solver_for([candidate(.5), candidate(1.)])
    assert solver.solve(np.eye(4), collision_check=lambda q: True) is None


@pytest.mark.parametrize('solutions', [[], [candidate(np.nan)], [candidate(np.inf)]])
def test_ik_returns_none_without_checking_invalid_candidates(solutions):
    checked = []
    solver = solver_for(solutions)
    assert solver.solve(np.eye(4), collision_check=lambda q: checked.append(q)) is None
    assert checked == []


def test_ik_sorts_before_collision_checks_and_stops_at_first_clear_candidate():
    checked = []
    solver = solver_for([candidate(1.5), candidate(.1), candidate(.3), candidate(4.)])

    def in_collision(q):
        checked.append(q[0])
        return q[0] == .1

    result = solver.solve(np.eye(4), reference_q=np.zeros(6), collision_check=in_collision)
    np.testing.assert_array_equal(result, candidate(.3))
    assert checked == [.1, .3]


def test_ik_preserves_input_order_without_reference_and_exits_early():
    checked = []
    solver = solver_for([candidate(.5), candidate(.1)])
    result = solver.solve(np.eye(4), collision_check=lambda q: checked.append(q[0]))
    np.testing.assert_array_equal(result, candidate(.5))
    assert checked == [.5]


def test_ik_equal_distance_candidates_keep_input_order():
    solver = solver_for([candidate(.5), candidate(-.5)])
    np.testing.assert_array_equal(solver.solve(np.eye(4), reference_q=np.zeros(6)), candidate(.5))


def test_ik_filters_out_of_limits_before_checking_collisions():
    checked = []
    solver = solver_for([candidate(4.), candidate(.5), candidate(-4.)])
    result = solver.solve(np.eye(4), collision_check=lambda q: checked.append(q[0]))
    np.testing.assert_array_equal(result, candidate(.5))
    assert checked == [.5]
