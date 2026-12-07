"""Checks for exercises/ch03_ik_vs_planning.py"""

import numpy as np

from core.collision_manager import Box, ShapeCollisionManager
from core.kinematics.ur_kinematics import URKinematics
from core.pose_utils import make_transform
from core.robot_model import UR5RobotModel
from exercises import load

ex = load("03")


def _cand(q0):
    q = np.zeros(6)
    q[0] = q0
    return q


def test_empty_or_all_invalid_returns_none():
    limits = (np.full(6, -3.0), np.full(6, 3.0))
    ref = np.zeros(6)
    assert ex.select_ik_solution(np.empty((0, 6)), ref, limits) is None, (
        "Empty (0, 6) candidate array must return None."
    )
    bad = np.array([_cand(np.nan), _cand(np.inf), _cand(5.0), _cand(-5.0)])
    checked = []
    assert ex.select_ik_solution(bad, ref, limits, collision_check=lambda q: checked.append(q) or False) is None, (
        "Out-of-limits or non-finite candidates must be rejected -> return None."
    )
    assert checked == [], (
        "Filter non-finite and out-of-limits candidates BEFORE calling collision_check."
    )


def test_picks_closest_in_limits_and_skips_collisions():
    limits = (np.full(6, -3.0), np.full(6, 3.0))
    cands = np.array([_cand(1.2), _cand(0.1), _cand(0.4), _cand(9.0)])
    checked = []

    def collide(q):
        checked.append(float(q[0]))
        return np.isclose(q[0], 0.1)

    picked = ex.select_ik_solution(cands, np.zeros(6), limits, collision_check=collide)
    assert picked is not None, "Expected candidate 0.4 to be selected after skipping colliding 0.1."
    np.testing.assert_allclose(picked, _cand(0.4))
    assert checked == [0.1, 0.4], (
        "Sort valid candidates by distance to reference_q first, then stop at the first clear one."
    )


def test_ties_preserve_candidate_order():
    limits = (np.full(6, -3.0), np.full(6, 3.0))
    cands = np.array([_cand(0.5), _cand(-0.5)])
    picked = ex.select_ik_solution(cands, np.zeros(6), limits)
    assert picked is not None
    np.testing.assert_allclose(picked, _cand(0.5), err_msg="Use a stable sort so ties keep candidate order.")


def test_real_ur5_branches_around_box():
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, [Box([0.4, 0.0, 0.4], [0.15, 0.15, 0.4])]))
    T_goal = make_transform([0.4, 0.3, 0.4], np.eye(3))
    cands = URKinematics(robot.kinematics).inverse_kinematics(T_goal)
    q_ref = np.array([0.0, -1.57, 1.05, -1.05, -1.57, 0.0])

    picked = ex.select_ik_solution(cands, q_ref, robot.joint_limits(), collision_check=robot.in_collision)
    assert picked is not None, "At least one IK branch reaches [0.4, 0.3, 0.4] without hitting the box."
    assert not robot.in_collision(picked), "Returned IK branch must be collision-free."
    np.testing.assert_allclose(robot.fk(picked), T_goal, atol=1e-9, rtol=0)
