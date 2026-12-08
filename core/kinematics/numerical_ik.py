"""Numerical inverse kinematics for any revolute chain: damped least squares on chapter 02's Jacobian (#157).

The UR arms have a closed-form solution (URKinematics: exact, every branch, microseconds). An arm of another shape,
such as the 5-joint SO-101, doesn't, so IKSolver uses this instead. Each step solves

    dq = J^T (J J^T + lambda^2 I)^-1 e

for the task error e, then clamps q to the joint limits. The damping lambda keeps the step bounded near a
singularity, where J J^T is nearly singular and the plain pseudo-inverse would ask for huge joint speeds (chapter 02's
manipulability ellipse collapsing). Several starts (the caller's seed, then fixed pseudo-random ones) find several
solutions where they exist; each one is checked against FK before it is returned.

What "reaching a pose" means depends on how many joints there are. Six or more: the whole pose (position and
orientation). Five, like the SO-101: the position and the tool's approach axis (its z axis), as five joints can't also
choose the roll about that axis independently. Fewer: the position.
"""

import numpy as np

FULL_POSE, POSITION_AND_AXIS, POSITION = "pose", "position+axis", "position"
STALL_STEPS, STALL_GAIN = 10, 0.01   # give up on a start when 10 steps cut the error by less than 1 %


def default_task(dof):
    """The task a chain with ``dof`` joints can solve in general: see the module docstring."""
    return FULL_POSE if dof >= 6 else POSITION_AND_AXIS if dof == 5 else POSITION


class NumericalIK:
    """Damped-least-squares IK for a ``URDFKinematics`` chain.

    ``inverse_kinematics(pose, seed=None)`` returns an (N, dof) array of distinct solutions inside the joint limits,
    each within ``position_tol`` (metres) and ``angle_tol`` (radians) of the target, or (0, dof) when none is found:
    the target is out of reach, or only reachable outside the limits. Not finding one is not a proof that none exists
    (the closed-form UR solver is), but the starts are many and fixed, so the answer is repeatable.
    """

    def __init__(self, kinematics, task=None, damping=0.001, max_iterations=100, restarts=24,
                 position_tol=1e-5, angle_tol=1e-4, random_seed=0):
        self.kinematics = kinematics
        self.dof = len(kinematics.joints)
        self.task = task or default_task(self.dof)
        if self.task not in (FULL_POSE, POSITION_AND_AXIS, POSITION):
            raise ValueError(f"task must be {FULL_POSE!r}, {POSITION_AND_AXIS!r} or {POSITION!r}")
        self.damping = damping
        self.max_iterations = max_iterations
        self.restarts = restarts
        self.position_tol = position_tol
        self.angle_tol = angle_tol
        self.lower, self.upper = kinematics.joint_limits()
        # Fixed starts, so the same target always gives the same answer.
        self._starts = np.random.default_rng(random_seed).uniform(self.lower, self.upper, (restarts, self.dof))

    def error(self, frames, goal):
        """The task error (6,): position, then orientation, both in the world frame. For the axis task, the angular
        part is z x z_goal (its length is the sine of the angle between the axes); for the full pose, half the sum
        of the frame axes' cross products (Siciliano et al., "Robotics", 3.7.3)."""
        tool = frames[-1]
        e = np.zeros(6)
        e[:3] = goal[:3, 3] - tool[:3, 3]
        if self.task == POSITION_AND_AXIS:
            e[3:] = np.cross(tool[:3, 2], goal[:3, 2])
        elif self.task == FULL_POSE:
            e[3:] = 0.5 * sum(np.cross(tool[:3, i], goal[:3, i]) for i in range(3))
        return e

    def _rows(self, J, frames):
        """The Jacobian rows the task uses. For the axis task, a turn about the tool's own z axis doesn't move the
        axis, so that part of the angular velocity is projected out."""
        if self.task == POSITION:
            return J[:3]
        if self.task == POSITION_AND_AXIS:
            z = frames[-1, :3, 2]
            return np.vstack((J[:3], (np.eye(3) - np.outer(z, z)) @ J[3:]))
        return J

    def _reached(self, frames, goal):
        tool = frames[-1]
        if np.linalg.norm(goal[:3, 3] - tool[:3, 3]) > self.position_tol:
            return False
        if self.task == POSITION_AND_AXIS:
            return np.arccos(np.clip(tool[:3, 2] @ goal[:3, 2], -1, 1)) <= self.angle_tol
        if self.task == FULL_POSE:
            cos = (np.trace(tool[:3, :3].T @ goal[:3, :3]) - 1) / 2
            return np.arccos(np.clip(cos, -1, 1)) <= self.angle_tol
        return True

    def solve_from(self, goal, q):
        """One damped-least-squares descent from ``q``: the solution, or None if it stalls or runs out of steps."""
        q = np.clip(np.asarray(q, dtype=float), self.lower, self.upper)
        history = []
        for _ in range(self.max_iterations):
            frames = self.kinematics._chain_transforms(q)
            if self._reached(frames, goal):
                return q
            e = self.error(frames, goal)
            if self.task == POSITION:
                e = e[:3]
            history.append(np.linalg.norm(e))
            if len(history) > STALL_STEPS and history[-1] > (1 - STALL_GAIN) * history[-1 - STALL_STEPS]:
                return None                                   # a local minimum, or pressed against a limit
            J = self._rows(self.kinematics.jacobian(q, frames), frames)
            dq = J.T @ np.linalg.solve(J @ J.T + self.damping ** 2 * np.eye(len(J)), e)
            step = np.linalg.norm(dq)
            if step > 0.5:                                    # one big step can jump to another branch: shorten it
                dq *= 0.5 / step
            q = np.clip(q + dq, self.lower, self.upper)
        return q if self._reached(self.kinematics._chain_transforms(q), goal) else None

    def inverse_kinematics(self, pose, seed=None):
        """Distinct solutions for ``pose`` (a 4x4 transform), nearest the seed's first: see the class docstring."""
        pose = np.asarray(pose, dtype=float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("Pose must be a finite 4x4 homogeneous transform")
        starts = self._starts if seed is None else np.vstack((np.asarray(seed, dtype=float)[None], self._starts))
        solutions = []
        for start in starts:
            q = self.solve_from(pose, start)
            if q is not None and not any(np.allclose(q, other, atol=1e-3) for other in solutions):
                solutions.append(q)
        return np.array(solutions).reshape(-1, self.dof)
