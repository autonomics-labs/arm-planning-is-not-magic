"""REFERENCE SOLUTION. Chapter 05 — Sampling-based planning: the two tiny functions every RRT is built on.

An RRT grows a tree: sample a random configuration q_rand, find the tree node nearest
to it, and take one bounded step from that node toward q_rand. That's it.

Run the checks with:  python -m exercises check 05
"""

import numpy as np


def nearest(nodes, q) -> int:
    """Return the index of the node in `nodes` closest to q (Euclidean distance in C-space).

    nodes: sequence of configurations, each an array of shape (dof,)
    """
    distances = np.linalg.norm(np.asarray(nodes, dtype=float) - np.asarray(q, dtype=float), axis=1)
    return int(np.argmin(distances))


def steer(q_near, q_rand, step) -> np.ndarray:
    """Move from q_near toward q_rand by at most `step` (radians, Euclidean norm).

    If q_rand is within `step` of q_near, return q_rand itself (we can reach it).
    Otherwise return the point exactly `step` away from q_near along the line to q_rand.
    """
    q_near, q_rand = np.asarray(q_near, dtype=float), np.asarray(q_rand, dtype=float)
    delta = q_rand - q_near
    distance = float(np.linalg.norm(delta))
    if distance <= step:
        return q_rand.copy()
    return q_near + delta * (step / distance)
