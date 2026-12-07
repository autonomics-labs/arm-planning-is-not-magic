"""UR-specific IK must close against the robot's FK, not a second model."""

import numpy as np
import pytest

from core.kinematics.ur_kinematics import URKinematics
from core.kinematics.urdf_kinematics import URDFKinematics
from core.robot_model import UR5RobotModel


def assert_pose_solutions(kinematics, solver, target):
    solutions = solver.inverse_kinematics(target)
    assert solutions.ndim == 2 and solutions.shape[1] == 6
    assert 1 <= len(solutions) <= 8
    assert np.isfinite(solutions).all()
    for q in solutions:
        np.testing.assert_allclose(kinematics.forward_kinematics(q), target, atol=1e-9, rtol=0)
    return solutions


def test_ik_closes_against_urdf_fk_for_1000_random_in_limit_configurations():
    robot = UR5RobotModel()
    fk = URDFKinematics()
    solver = URKinematics(fk)
    lower, upper = robot.joint_limits()
    for q in np.random.default_rng(33).uniform(lower, upper, size=(1000, 6)):
        assert_pose_solutions(fk, solver, robot.fk(q))


def test_ik_reaches_the_previously_inaccurate_notebook_target():
    fk = URDFKinematics()
    target = fk.forward_kinematics(np.array([.5, -.5, .3, -.7, .2, 0.]))
    assert_pose_solutions(fk, URKinematics(fk), target)


def test_folded_arm_target_has_eight_distinct_branches():
    fk = URDFKinematics()
    target = fk.forward_kinematics(np.array([.5, -1., 1.5, -.7, .8, .2]))
    solutions = assert_pose_solutions(fk, URKinematics(fk), target)
    assert len(solutions) == 8
    for i, q in enumerate(solutions):
        delta = (solutions[i+1:] - q + np.pi) % (2*np.pi) - np.pi
        assert not np.any(np.all(np.abs(delta) < 1e-8, axis=1))


@pytest.mark.parametrize('wrist', [0., np.pi, -np.pi, 1e-10, np.pi-1e-9])
def test_ik_singular_or_near_singular_wrists_return_only_verified_branches(wrist):
    fk = URDFKinematics()
    target = fk.forward_kinematics(np.array([.5, -.8, .4, -.6, wrist, 0.]))
    solutions = assert_pose_solutions(fk, URKinematics(fk), target)
    if abs(np.sin(wrist)) < 1e-12:
        assert len(solutions) < 8


@pytest.mark.parametrize('elbow', [0., np.pi])
def test_ik_straight_elbow_does_not_return_duplicate_branches(elbow):
    fk = URDFKinematics()
    target = fk.forward_kinematics(np.array([.3, -.7, elbow, -.5, .8, .2]))
    solutions = assert_pose_solutions(fk, URKinematics(fk), target)
    assert len(solutions) < 8


def test_ik_at_the_shoulder_reach_boundary_keeps_a_verified_solution():
    fk = URDFKinematics()
    # A vertical arm puts the wrist exactly on the lateral-offset cylinder,
    # where the two shoulder sides merge and floating point can cross 1.
    q = [0., -fk.joints[1].rpy[1], 0., -fk.joints[3].rpy[1], .8, .2]
    target = fk.forward_kinematics(q)
    solutions = assert_pose_solutions(fk, URKinematics(fk), target)
    assert len(solutions) < 8


def test_unreachable_target_returns_an_empty_six_column_array():
    target = np.eye(4)
    target[:3, 3] = [10., 10., 10.]
    result = URKinematics().inverse_kinematics(target)
    assert result.shape == (0, 6)


@pytest.mark.parametrize('target', [np.eye(3), np.full((4, 4), np.nan), np.diag([2., 1., 1., 1.])])
def test_ik_rejects_malformed_nonfinite_or_nonrigid_targets(target):
    with pytest.raises(ValueError, match='pose|Pose'):
        URKinematics().inverse_kinematics(target)
