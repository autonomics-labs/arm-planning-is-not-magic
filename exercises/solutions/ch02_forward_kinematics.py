"""REFERENCE SOLUTION. Chapter 02 — Forward kinematics & the Jacobian: map joint speeds to tool twist.

Given a joint configuration q, the geometric Jacobian J(q) has shape (6, N) and
maps joint velocities q_dot to end-effector linear and angular velocity:
    [v; omega] = J(q) @ q_dot

For each revolute joint i:
    - Look up T = frames[joint.child] from kinematics.link_transforms(q)
    - World joint axis:  z_i = T[:3, :3] @ joint.axis
    - World joint point: p_i = T[:3, 3]
    - Column i of J:     [z_i x (p_ee - p_i); z_i]   where p_ee = frames["ee_link"][:3, 3]

Run the checks with:  python -m exercises check 02
"""

import numpy as np


def geometric_jacobian(kinematics, q) -> np.ndarray:
    """Return the (6, N) world-frame geometric Jacobian [linear; angular] at q.

    Hint: call kinematics.link_transforms(q) once, grab p_ee = frames["ee_link"][:3, 3],
    then loop over enumerate(kinematics.joints) and fill J[:3, i] and J[3:, i].
    """
    frames = kinematics.link_transforms(q)
    p_ee = frames["ee_link"][:3, 3]
    J = np.zeros((6, len(kinematics.joints)), dtype=float)
    for i, joint in enumerate(kinematics.joints):
        T = frames[joint.child]
        z_i = T[:3, :3] @ np.asarray(joint.axis, dtype=float)
        p_i = T[:3, 3]
        J[:3, i] = np.cross(z_i, p_ee - p_i)
        J[3:, i] = z_i
    return J
