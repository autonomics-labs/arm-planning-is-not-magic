"""Reference solution for optional A5's DLS step and bounded convergence loop."""

import numpy as np

from core.kinematics.numerical_ik import NumericalIK


def dls_step(J, e, damping):
    return J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(len(J)), e)


def solve(kinematics, goal, q0):
    helper = NumericalIK(kinematics, restarts=0)
    q = np.clip(np.array(q0, dtype=float, copy=True), helper.lower, helper.upper)
    for _ in range(100):
        frames = kinematics._chain_transforms(q)
        if helper._reached(frames, goal):
            return q
        e = helper.error(frames, goal)
        J = helper._rows(kinematics.jacobian(q, frames), frames)
        dq = dls_step(J, e, helper.damping)
        length = np.linalg.norm(dq)
        if length > 0.5:
            dq *= 0.5 / length
        q = np.clip(q + dq, helper.lower, helper.upper)
    return q if helper._reached(kinematics._chain_transforms(q), goal) else None
