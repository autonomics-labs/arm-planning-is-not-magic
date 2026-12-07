"""Tool-space motion (chapter 11): straight lines by IK at every step, and constraints on the tool pose.

``cartesian_line`` is the algorithm behind MoveIt's ``computeCartesianPath``. It places poses every few millimetres
along a straight line, solves exact IK at each one (chapter 03), keeps the branch closest to the previous solution,
and stops at the first pose it can't reach smoothly or safely. Like MoveIt, it returns the fraction of the line it
achieved instead of raising.

The constraint functions return F(q), which is zero exactly when the constraint holds. They are the input that
OMPL's constrained planners need (``planners/constrained.py``).
"""

from dataclasses import dataclass

import numpy as np

from core.kinematics.ur_kinematics import URKinematics

# Side grasp: the gripper approaches along the tool x-axis; a held cup's axis is the tool z-axis, pointing down.
TOOL_Z_DOWN = np.diag([1.0, -1.0, -1.0])


@dataclass
class CartesianPath:
    """What ``cartesian_line`` achieved: the joint path so far, the fraction of the line, and why it stopped."""

    path: np.ndarray          # (k, 6) joint configurations, one per solved pose
    fraction: float           # 1.0 when the whole line was solved, like MoveIt's return value
    reason: str               # why it stopped: "ok", "no IK", "joint jump" or "collision"
    status: str               # the same in words, with the step where it happened
    max_joint_step: float     # largest single-joint change between consecutive poses [rad]


def tool_pose(position, rotation=TOOL_Z_DOWN):
    """A 4x4 tool pose from a position and a rotation matrix."""
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = position
    return pose


def cartesian_line(robot, start, end, q_seed, rotation=TOOL_Z_DOWN, step=0.005, max_joint_step=0.05):
    """Move the tool in a straight line from ``start`` to ``end`` with a fixed orientation.

    Solves IK every ``step`` metres, picks the branch nearest the previous configuration (``q_seed`` for the first
    pose), and stops at the first pose that has no IK solution within the joint limits, needs a joint to move more
    than ``max_joint_step`` rad in one step (a branch flip, or joints racing near a singularity), or is in collision.
    ``max_joint_step`` is absolute, so scale it with ``step`` (MoveIt uses a threshold relative to the mean step).

    Collisions are checked only at the poses, so the gap between two checks is the step between two poses: no joint
    moves more than ``max_joint_step`` in it. That limit is per joint, while the course's edge resolution (chapter
    04) is the Euclidean step through all six joints, so with the defaults one pose step can reach
    sqrt(6) x 0.05 = 0.12 rad. Lower ``max_joint_step`` for a tighter check; raise it and the gaps grow.
    ``q_seed`` only picks the branch: ``path[0]`` is the solution nearest to it, and the robot must first move there.
    """
    start, end = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    steps = max(1, int(np.ceil(np.linalg.norm(end - start) / step)))
    ik = URKinematics(robot.kinematics)
    lower, upper = robot.joint_limits()
    path, previous, largest = [], np.asarray(q_seed, dtype=float), 0.0
    for i in range(steps + 1):
        position = start + (end - start) * i / steps
        # IK returns every angle in (-pi, pi], but most UR5 joints turn +-2pi: shift each solution by whole turns
        # toward the previous configuration first, or a joint crossing pi would look like a 2pi jump.
        unwrapped = (s + 2 * np.pi * np.round((previous - s) / (2 * np.pi))
                     for s in ik.inverse_kinematics(tool_pose(position, rotation)))
        solutions = [q for q in unwrapped if np.all(q >= lower) and np.all(q <= upper)]
        if not solutions:
            reason, status = "no IK", f"no IK solution within the joint limits at step {i}"
            break
        q = min(solutions, key=lambda s: np.linalg.norm(s - previous))
        jump = float(np.abs(q - previous).max()) if path else 0.0
        if jump > max_joint_step:
            joint = int(np.argmax(np.abs(q - previous)))
            reason = "joint jump"
            status = (f"joint {joint + 1} would move {jump:.3f} rad in one step at step {i} (more than max_joint_step: "
                      "a branch flip, joints racing near a singularity, or steps too long)")
            break
        if robot.in_collision(q):
            reason, status = "collision", f"collision at step {i}"
            break
        path.append(q)
        previous, largest = q, max(largest, jump)
    else:
        reason = status = "ok"
    fraction = (len(path) - 1) / steps if path else 0.0
    return CartesianPath(np.array(path).reshape(-1, 6), fraction, reason, status, largest)


def tilt_deg(robot, q):
    """How far the held cup leans from upright: the angle between the tool z-axis and straight down [deg]."""
    return float(np.degrees(np.arccos(np.clip(-robot.fk(q)[2, 2], -1.0, 1.0))))


def upright(robot):
    """F(q) for "keep the cup upright": the tool z-axis has no horizontal part. 2 equations, so the allowed
    configurations form a 4-D surface inside the 6-D joint space."""
    def error(q):
        z_axis = robot.fk(q)[:3, 2]
        return z_axis[:2].copy()
    return error


def upright_at_height(robot, height):
    """F(q) for "carry the tray level at a fixed height": upright, and the tool at ``height`` metres. 3 equations,
    a 3-D surface."""
    def error(q):
        pose = robot.fk(q)
        return np.array([pose[0, 2], pose[1, 2], pose[2, 3] - height])
    return error
