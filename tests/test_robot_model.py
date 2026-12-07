"""
Tests for the UR5 robot model (core/robot_model.py).

The RobotModel ABC defines the minimal interface a motion planner needs:
  - dof()             — how many joints?
  - joint_limits()    — what are the valid ranges?
  - fk(q)             — where is the end-effector?
  - distance(q1, q2)  — how far apart are two configs in C-space?
  - link_positions(q) — where are all the links (for collision checking)?
  - in_collision(q)   — is this configuration in collision?
  - name              — human-readable identifier

These tests verify that UR5RobotModel satisfies the contract correctly.
"""

import numpy as np
import pytest

from core.kinematics.urdf_kinematics import URDFKinematics
from core.robot_model import UR5RobotModel

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture
def robot():
    """Default UR5 with OPW kinematics and no collision manager."""
    return UR5RobotModel(use_opw=True, collision_manager=None)


@pytest.fixture
def q_zero():
    """All-zeros joint configuration — the 'home' pose."""
    return np.zeros(6)


@pytest.fixture
def q_test():
    """A non-trivial configuration well within joint limits."""
    return np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])


# ---------------------------------------------------------------------------
# DOF and limits
# ---------------------------------------------------------------------------

def test_dof(robot):
    """UR5 is a 6-DOF robot; dof() must return 6."""
    assert robot.dof() == 6


def test_joint_limits_shape(robot):
    """joint_limits() returns (lower, upper); each must be a length-6 vector."""
    lower, upper = robot.joint_limits()
    assert lower.shape == (6,), "lower limits must have shape (6,)"
    assert upper.shape == (6,), "upper limits must have shape (6,)"


def test_joint_limits_ordering(robot):
    """Every joint's lower limit must be strictly less than its upper limit."""
    lower, upper = robot.joint_limits()
    assert np.all(lower < upper), "lower limits must be less than upper limits for every joint"


def test_name(robot):
    """name property must return a non-empty string that identifies the robot."""
    assert isinstance(robot.name, str)
    assert len(robot.name) > 0


# ---------------------------------------------------------------------------
# Forward kinematics
# ---------------------------------------------------------------------------

def test_fk_home_position(robot, q_zero):
    """FK at the zero configuration must return a valid 4x4 homogeneous matrix."""
    T = robot.fk(q_zero)
    assert T.shape == (4, 4), "FK result must be a 4x4 transformation matrix"


def test_fk_returns_valid_rotation(robot, q_test):
    """The top-left 3x3 block of FK must be a proper rotation matrix (R @ R.T = I)."""
    T = robot.fk(q_test)
    R = T[:3, :3]
    # A valid rotation matrix satisfies R @ R.T == I (up to floating-point error)
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-6), \
        "Rotation part of FK is not orthogonal — FK may be incorrect"


# ---------------------------------------------------------------------------
# Distance metric
# ---------------------------------------------------------------------------

def test_distance_zero(robot, q_test):
    """Distance from a configuration to itself must be exactly 0."""
    assert robot.distance(q_test, q_test) == 0.0


def test_distance_symmetric(robot, q_zero, q_test):
    """Distance must be symmetric: d(q1, q2) == d(q2, q1)."""
    assert np.isclose(robot.distance(q_zero, q_test), robot.distance(q_test, q_zero))


def test_distance_triangle_inequality(robot):
    """Distance must satisfy the triangle inequality: d(a, c) <= d(a, b) + d(b, c)."""
    a = np.zeros(6)
    b = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])
    c = np.array([0.3, -0.3, 0.1, -0.4, 0.1, 0.0])
    assert robot.distance(a, c) <= robot.distance(a, b) + robot.distance(b, c) + 1e-9


# ---------------------------------------------------------------------------
# Link positions
# ---------------------------------------------------------------------------

def test_link_positions_shape(robot, q_zero):
    """link_positions(q) must return a (9, 3) array covering base through wrist and EE."""
    positions = robot.link_positions(q_zero)
    assert positions.shape == (9, 3), \
        f"Expected (9, 3) link positions, got {positions.shape}"


def test_link_positions_base_at_origin(robot, q_zero):
    """The base link position must be at the world origin [0, 0, 0]."""
    positions = robot.link_positions(q_zero)
    assert np.allclose(positions[0], [0.0, 0.0, 0.0], atol=1e-6), \
        "Base link should be at the origin"


def test_link_positions_ee_matches_fk(robot, q_test):
    """The last link position must match the FK end-effector translation.

    link_positions and fk must agree on where the end-effector is —
    they use the same OPW kinematics under the hood.
    """
    positions = robot.link_positions(q_test)
    T = robot.fk(q_test)
    ee_from_fk = T[:3, 3]
    assert np.allclose(positions[-1], ee_from_fk, atol=1e-4), \
        "Last link position does not match FK end-effector position"


# ---------------------------------------------------------------------------
# Collision
# ---------------------------------------------------------------------------

def test_in_collision_no_manager(robot, q_zero):
    """A robot with no collision manager must report False for any configuration.

    This is the 'open world' assumption: if you haven't told the robot about
    any obstacles, it assumes it's collision-free.
    """
    # robot fixture has collision_manager=None
    assert robot.in_collision(q_zero) is False


# ---------------------------------------------------------------------------
# URDFKinematics link_transforms
# ---------------------------------------------------------------------------


@pytest.fixture
def urdf_kin():
    return URDFKinematics()


def test_link_transforms_returns_all_links(urdf_kin):
    q = np.zeros(6)
    transforms = urdf_kin.link_transforms(q)
    expected_links = [
        'base_link', 'shoulder_link', 'upper_arm_link',
        'forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'ee_link',
    ]
    for name in expected_links:
        assert name in transforms, f"Missing link: {name}"
        T = transforms[name]
        assert T.shape == (4, 4), f"{name} transform is not 4x4"
        assert np.allclose(T[3], [0, 0, 0, 1]), f"{name} last row not [0,0,0,1]"


def test_link_transforms_base_is_identity(urdf_kin):
    transforms = urdf_kin.link_transforms(np.zeros(6))
    assert np.allclose(transforms['base_link'], np.eye(4))


def test_link_transforms_ee_matches_forward_kinematics(urdf_kin):
    """EE transform from link_transforms must match forward_kinematics."""
    q = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.1])
    transforms = urdf_kin.link_transforms(q)
    T_fk = urdf_kin.forward_kinematics(q)
    assert np.allclose(transforms['ee_link'], T_fk, atol=1e-10)


# ---------------------------------------------------------------------------
# API contract tests — prevent regression on IKSolver and smooth_path signatures
# ---------------------------------------------------------------------------

def test_ik_solver_requires_two_args():
    """IKSolver.__init__ must require robot AND ik_solver — not just robot."""
    import inspect

    from core.pose_utils import IKSolver
    sig = inspect.signature(IKSolver.__init__)
    params = [p for p in sig.parameters if p != 'self']
    assert len(params) >= 2, \
        f"IKSolver.__init__ must accept at least 2 args (robot, ik_solver), got: {params}"
    assert 'ik_solver' in params, f"IKSolver must have ik_solver param, got: {params}"


def test_smooth_path_kwargs():
    """smooth_path uses shortcut_iterations= not iterations=."""
    import inspect

    from core.path_smoothing import smooth_path
    sig = inspect.signature(smooth_path)
    params = list(sig.parameters.keys())
    assert 'shortcut_iterations' in params, \
        f"smooth_path must have shortcut_iterations param, got: {params}"
    assert 'iterations' not in params, \
        "smooth_path does not have iterations= param (use shortcut_iterations=)"


def test_opw_fk_ik_roundtrip_and_link_positions(robot):
    """OPW FK, IK, and link_positions must remain consistent and handle unreachable poses."""
    opw = robot._opw_kinematics
    q = np.array([0.4, -1.1, 0.9, -0.7, 0.5, -0.3])
    T = opw.forward_kinematics(q)
    pos = opw.link_positions(q)
    assert pos.shape == (5, 3)
    assert np.allclose(pos[0], [0.0, 0.0, 0.0], atol=1e-12)
    assert np.allclose(pos[-1], T[:3, 3], atol=1e-12)

    sols = opw.inverse_kinematics(T)
    assert sols.shape == (8, 6)
    valid = [s for s in sols if not np.any(np.isnan(s))]
    assert len(valid) > 0
    assert any(np.allclose(opw.forward_kinematics(s), T, atol=1e-6) for s in valid)

    T_far = np.eye(4)
    T_far[:3, 3] = [10.0, 10.0, 10.0]
    sols_far = opw.inverse_kinematics(T_far)
    assert sols_far.shape == (8, 6)
    assert np.all(np.isnan(sols_far))
