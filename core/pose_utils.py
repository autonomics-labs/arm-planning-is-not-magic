"""Pose utilities: build a 4x4 transform, and pick the best IK solution for a target pose.

For rotations in other forms (quaternions, Euler angles), use SciPy: ``scipy.spatial.transform.Rotation``.
"""

from typing import Callable, Optional, Union

import numpy as np


def make_transform(
    position: Union[list, np.ndarray],
    rotation: Optional[Union[list, np.ndarray]] = None,
) -> np.ndarray:
    """A 4x4 homogeneous transform from a position [x, y, z] and a 3x3 rotation matrix (identity if None).

    A quaternion or Euler angles: convert first, e.g. ``Rotation.from_quat(q).as_matrix()``.
    """
    T = np.eye(4)
    T[:3, 3] = np.array(position)
    if rotation is None:
        return T
    rotation = np.array(rotation)
    if rotation.shape != (3, 3):
        raise ValueError(f"rotation must be a 3x3 rotation matrix, got shape {rotation.shape}")
    T[:3, :3] = rotation
    return T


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
