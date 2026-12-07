"""Checks for exercises/ch02_forward_kinematics.py"""

import numpy as np

from core.robot_model import UR5RobotModel
from exercises import load

ex = load("02")


def _finite_diff_jacobian(kinematics, q, eps=1e-7):
    R0 = kinematics.forward_kinematics(q)[:3, :3]
    J_fd = np.zeros((6, len(kinematics.joints)))
    for i in range(len(kinematics.joints)):
        dq = np.zeros_like(q, dtype=float)
        dq[i] = eps
        Tp = kinematics.forward_kinematics(q + dq)
        Tm = kinematics.forward_kinematics(q - dq)
        J_fd[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * eps)
        skew = ((Tp[:3, :3] - Tm[:3, :3]) / (2 * eps)) @ R0.T
        J_fd[3:, i] = [skew[2, 1], skew[0, 2], skew[1, 0]]
    return J_fd


def test_shape_and_finiteness():
    robot = UR5RobotModel()
    q = np.array([0.5, -1.0, 1.5, -0.7, 0.8, 0.2])
    J = ex.geometric_jacobian(robot.kinematics, q)
    assert isinstance(J, np.ndarray) and J.shape == (6, 6), (
        f"Expected a (6, 6) numpy array, got {type(J).__name__} with shape {getattr(J, 'shape', None)}."
    )
    assert np.isfinite(J).all(), "Jacobian contains NaN or Inf values."


def test_linear_and_angular_blocks_match_finite_differences():
    robot = UR5RobotModel()
    lower, upper = robot.joint_limits()
    for q in np.random.default_rng(2).uniform(lower, upper, size=(10, 6)):
        J = ex.geometric_jacobian(robot.kinematics, q)
        J_fd = _finite_diff_jacobian(robot.kinematics, q)
        assert np.allclose(J[3:], J_fd[3:], atol=1e-7, rtol=0), (
            "Angular rows J[3:] disagree with finite differences. "
            "Did you rotate joint.axis into the world frame via T[:3, :3] @ joint.axis?"
        )
        assert np.allclose(J[:3], J_fd[:3], atol=1e-7, rtol=0), (
            "Linear rows J[:3] disagree with finite differences. "
            "Check that p_ee comes from frames['ee_link'][:3, 3] (not wrist_3_link) "
            "and that the cross product is np.cross(z_i, p_ee - p_i) in that order."
        )


def test_detects_wrist_singularity_and_healthy_rank():
    robot = UR5RobotModel()
    q_good = np.array([0.5, -1.0, 1.5, -0.7, 0.8, 0.2])
    q_wrist = np.array([0.5, -1.0, 1.5, -0.7, 0.0, 0.2])
    s_good = np.linalg.svd(ex.geometric_jacobian(robot.kinematics, q_good), compute_uv=False)
    s_wrist = np.linalg.svd(ex.geometric_jacobian(robot.kinematics, q_wrist), compute_uv=False)
    assert s_good[-1] > 0.1, "Folded configuration should be full-rank (smallest singular value > 0.1)."
    assert s_wrist[-1] < 1e-10, "At q[4] = 0 (wrist singularity), smallest singular value must drop to ~0."
