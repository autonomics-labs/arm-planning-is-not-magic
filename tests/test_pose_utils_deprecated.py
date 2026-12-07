"""Rotation helpers in core/pose_utils.py deprecated in 1.1.0 and removed in 2.0.0.

Until then they must warn, and they must still agree with SciPy, which is what each warning
tells you to use instead (#75). Delete this file together with the helpers.
"""

import warnings

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from core import pose_utils
from core.pose_utils import IKSolver
from core.robot_model import UR5RobotModel

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

angles = st.floats(-np.pi, np.pi)
quaternions = st.lists(st.floats(-1, 1), min_size=4, max_size=4).map(np.array).filter(
    lambda q: np.linalg.norm(q) > 0.1)


@settings(max_examples=100)
@given(quaternions, angles, angles, angles)
def test_deprecated_rotation_helpers_warn_and_still_match_scipy(quat, roll, pitch, yaw):
    with pytest.warns(DeprecationWarning, match="removed in 2.0.0"):
        R = pose_utils.quaternion_to_rotation_matrix(quat)
    np.testing.assert_allclose(R, Rotation.from_quat(quat).as_matrix(), atol=1e-12)

    with pytest.warns(DeprecationWarning, match="removed in 2.0.0"):
        back = pose_utils.rotation_matrix_to_quaternion(R)
    expected = Rotation.from_matrix(R).as_quat()
    assert min(np.abs(back - expected).max(), np.abs(back + expected).max()) < 1e-9   # q ~ -q

    with pytest.warns(DeprecationWarning, match="removed in 2.0.0"):
        E = pose_utils.euler_to_rotation_matrix(roll, pitch, yaw)
    np.testing.assert_allclose(E, Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix(), atol=1e-12)

    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, [0.1, -0.2, 0.3]
    with pytest.warns(DeprecationWarning, match="removed in 2.0.0"):
        position, q = pose_utils.transform_to_pose(T)
    np.testing.assert_array_equal(position, [0.1, -0.2, 0.3])
    np.testing.assert_allclose(Rotation.from_quat(q).as_matrix(), R, atol=1e-9)


def test_make_transform_warns_only_for_quaternion_and_euler_rotations():
    R = Rotation.from_euler("xyz", [0.1, 0.2, 0.3]).as_matrix()
    with warnings.catch_warnings():
        warnings.simplefilter("error")                        # the supported forms stay silent
        np.testing.assert_array_equal(pose_utils.make_transform([1, 2, 3])[:3, :3], np.eye(3))
        np.testing.assert_array_equal(pose_utils.make_transform([1, 2, 3], R)[:3, :3], R)
    for rotation in (Rotation.from_matrix(R).as_quat(), [0.1, 0.2, 0.3]):
        with pytest.warns(DeprecationWarning, match="3x3 rotation matrix"):
            T = pose_utils.make_transform([1, 2, 3], rotation)
        np.testing.assert_allclose(T[:3, :3], R, atol=1e-12)


def test_solve_from_position_warns_once_and_matches_solve():
    robot = UR5RobotModel()
    target = robot.fk(np.array([0.3, -1.2, 1.4, -1.6, -1.5, 0.2]))
    solver = IKSolver(robot)
    with pytest.warns(DeprecationWarning) as caught:
        q = solver.solve_from_position(target[:3, 3], target[:3, :3])
    assert len(caught) == 1 and "solve_from_position" in str(caught[0].message)
    np.testing.assert_array_equal(q, solver.solve(target))
