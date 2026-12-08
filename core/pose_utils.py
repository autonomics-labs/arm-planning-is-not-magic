"""Pose and transformation utilities for robot motion planning.

This module provides utilities for working with poses, rotations, and
transformations commonly used in robotics.
"""

import warnings
from typing import Callable, Optional, Union

import numpy as np

from core._deprecation import deprecated


def _deprecated(name: str, instead: str) -> None:
    """Warn that ``name`` goes away in 2.0.0 (deprecated in 1.1.0: nothing in the course uses it)."""
    deprecated(name, instead, stacklevel=4)


def quaternion_to_rotation_matrix(quat: np.ndarray) -> np.ndarray:
    """Deprecated in 1.1.0: use ``scipy.spatial.transform.Rotation.from_quat(quat).as_matrix()``."""
    _deprecated("quaternion_to_rotation_matrix", "scipy.spatial.transform.Rotation.from_quat(q).as_matrix()")
    return _quaternion_to_rotation_matrix(quat)


def _quaternion_to_rotation_matrix(quat: np.ndarray) -> np.ndarray:
    """
    Convert quaternion to 3x3 rotation matrix.

    Args:
        quat: Quaternion as [x, y, z, w] (PyBullet/ROS convention)

    Returns:
        3x3 rotation matrix
    """
    q = np.array(quat, dtype=float)
    if len(q) != 4:
        raise ValueError("Quaternion must have 4 elements")

    # Normalize
    q = q / np.linalg.norm(q)

    # PyBullet uses [x, y, z, w] format
    x, y, z, w = q

    # Convert to rotation matrix
    R = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])
    return R


def rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """Deprecated in 1.1.0: use ``scipy.spatial.transform.Rotation.from_matrix(R).as_quat()``."""
    _deprecated("rotation_matrix_to_quaternion", "scipy.spatial.transform.Rotation.from_matrix(R).as_quat()")
    return _rotation_matrix_to_quaternion(R)


def _rotation_matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """
    Convert 3x3 rotation matrix to quaternion.

    Args:
        R: 3x3 rotation matrix

    Returns:
        Quaternion as [x, y, z, w] (PyBullet/ROS convention)
    """
    trace = np.trace(R)

    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    return np.array([x, y, z, w])


def euler_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Deprecated in 1.1.0: use ``scipy.spatial.transform.Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()``."""
    _deprecated("euler_to_rotation_matrix", 'scipy.spatial.transform.Rotation.from_euler("xyz", rpy).as_matrix()')
    return _euler_to_rotation_matrix(roll, pitch, yaw)


def _euler_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    Convert Euler angles (ZYX convention) to 3x3 rotation matrix.

    Args:
        roll: Rotation around X axis (radians)
        pitch: Rotation around Y axis (radians)
        yaw: Rotation around Z axis (radians)

    Returns:
        3x3 rotation matrix
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    R = np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp, cp*sr, cp*cr],
    ])
    return R


def make_transform(
    position: Union[list, np.ndarray],
    rotation: Optional[Union[list, np.ndarray]] = None,
) -> np.ndarray:
    """
    Create 4x4 homogeneous transformation matrix.

    Args:
        position: [x, y, z] position
        rotation: Can be:
            - None: Identity rotation
            - 3x3 array: Rotation matrix
            - [x, y, z, w]: Quaternion (PyBullet convention), deprecated in 1.1.0
            - [roll, pitch, yaw]: Euler angles (radians), deprecated in 1.1.0

    Returns:
        4x4 transformation matrix
    """
    T = np.eye(4)
    T[:3, 3] = np.array(position)

    if rotation is None:
        return T

    rotation = np.array(rotation)

    if rotation.shape == (3, 3):
        T[:3, :3] = rotation
    elif rotation.shape == (4,):
        _deprecated("make_transform(position, quaternion)",
                    "a 3x3 rotation matrix, e.g. scipy's Rotation.from_quat(q).as_matrix()")
        T[:3, :3] = _quaternion_to_rotation_matrix(rotation)
    elif rotation.shape == (3,):
        _deprecated("make_transform(position, [roll, pitch, yaw])",
                    'a 3x3 rotation matrix, e.g. scipy\'s Rotation.from_euler("xyz", rpy).as_matrix()')
        T[:3, :3] = _euler_to_rotation_matrix(*rotation)
    else:
        raise ValueError(f"Invalid rotation shape: {rotation.shape}")

    return T


def transform_to_pose(T: np.ndarray) -> tuple:
    """
    Extract position and quaternion from 4x4 transform. Deprecated in 1.1.0.

    Args:
        T: 4x4 transformation matrix

    Returns:
        (position, quaternion) where position is [x,y,z] and quaternion is [x,y,z,w]
    """
    _deprecated("transform_to_pose", "T[:3, 3] and scipy's Rotation.from_matrix(T[:3, :3]).as_quat()")
    position = T[:3, 3].copy()
    quaternion = _rotation_matrix_to_quaternion(T[:3, :3])
    return position, quaternion


class IKSolver:
    """Wrapper for inverse kinematics solving with solution selection."""

    def __init__(self, robot, ik_solver=None):
        """
        Args:
            robot: Robot model with joint_limits() method
            ik_solver: Optional candidate solver for another robot or a test.
                By default a UR arm gets the exact closed-form solver (URKinematics) and any other chain
                the numerical one (NumericalIK, #157); both share robot.kinematics with FK.
        """
        self.robot = robot
        if ik_solver is None:
            if getattr(robot.kinematics, "is_ur_layout", True):
                from core.kinematics.ur_kinematics import URKinematics
                ik_solver = URKinematics(robot.kinematics)
            else:
                from core.kinematics.numerical_ik import NumericalIK
                ik_solver = NumericalIK(robot.kinematics)
        self.ik_solver = ik_solver

    def solve(
        self,
        target_pose: np.ndarray,
        reference_q: Optional[np.ndarray] = None,
        collision_check: Optional[Callable[[np.ndarray], bool]] = None,
    ) -> Optional[np.ndarray]:
        """
        Return the closest finite, in-limits, collision-free IK solution.

        Candidates are checked for collisions in distance order, stopping at
        the first clear configuration. Without a reference, solver order is
        preserved. If every candidate is rejected, return None.

        Args:
            target_pose: 4x4 target transformation matrix
            reference_q: Reference joint config for selecting closest solution
            collision_check: Optional collision checker, returns True if in collision

        Returns:
            Best joint configuration or None if no valid solution
        """
        from core.kinematics.numerical_ik import NumericalIK
        if isinstance(self.ik_solver, NumericalIK):          # it searches from a start: begin at the reference
            solutions = self.ik_solver.inverse_kinematics(target_pose, seed=reference_q)
        else:
            solutions = np.asarray(self.ik_solver.inverse_kinematics(target_pose), dtype=float)
        if solutions.size == 0:
            return None

        lower, upper = self.robot.joint_limits()
        mask = np.all(
            np.isfinite(solutions) & (solutions >= lower) & (solutions <= upper), axis=1
        )
        valid = solutions[mask]

        if reference_q is not None:
            distances = np.sum((valid - reference_q) ** 2, axis=1)
            valid = valid[np.argsort(distances, kind="stable")]

        for q in valid:
            if collision_check is None or not collision_check(q):
                return q
        return None

    def solve_from_position(
        self,
        position: np.ndarray,
        rotation: Optional[np.ndarray] = None,
        reference_q: Optional[np.ndarray] = None,
        collision_check: Optional[Callable[[np.ndarray], bool]] = None,
    ) -> Optional[np.ndarray]:
        """
        Solve IK from position and optional rotation. Deprecated in 1.1.0: build the 4x4 target
        yourself (``make_transform(position, R)``) and call :meth:`solve`.

        Args:
            position: [x, y, z] target position
            rotation: Optional rotation (quaternion, euler, or 3x3 matrix)
            reference_q: Reference joint config
            collision_check: Optional collision checker

        Returns:
            Best joint configuration or None
        """
        _deprecated("IKSolver.solve_from_position", "IKSolver.solve(make_transform(position, R))")
        with warnings.catch_warnings():     # warn once, not again for the rotation format
            warnings.simplefilter("ignore", FutureWarning)
            target_pose = make_transform(position, rotation)
        return self.solve(target_pose, reference_q, collision_check)
