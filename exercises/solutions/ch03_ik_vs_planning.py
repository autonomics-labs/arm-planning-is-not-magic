"""REFERENCE SOLUTION. Chapter 03 — Inverse kinematics vs planning: filter branches and pick the nearest clear goal.

Analytic IK returns up to 8 geometric branches (or an empty (0, 6) array if unreachable).
Before a planner can use them, an IK selector must:
1. Discard any row with non-finite entries or outside [lower, upper] joint limits.
2. Sort surviving candidates by squared distance to reference_q (preserving order on ties).
3. Return the first candidate that passes collision_check (returns False), or None if none do.

Run the checks with:  python -m exercises check 03
"""

from typing import Callable, Optional

import numpy as np


def select_ik_solution(
    candidates: np.ndarray,
    reference_q: np.ndarray,
    joint_limits: tuple[np.ndarray, np.ndarray],
    collision_check: Optional[Callable[[np.ndarray], bool]] = None,
) -> Optional[np.ndarray]:
    """Pick the closest finite, in-limits, collision-free IK branch, or None.

    Hint: convert candidates to an (N, dof) float array, filter with np.isfinite and
    (lower <= q <= upper) BEFORE sorting by np.sum((valid - reference_q) ** 2, axis=1)
    with kind='stable', then return the first candidate where collision_check(q) is False.
    """
    solutions = np.asarray(candidates, dtype=float)
    if solutions.size == 0:
        return None

    lower, upper = joint_limits
    mask = np.all(np.isfinite(solutions) & (solutions >= lower) & (solutions <= upper), axis=1)
    valid = solutions[mask]
    if valid.size == 0:
        return None

    ref = np.asarray(reference_q, dtype=float)
    order = np.argsort(np.sum((valid - ref) ** 2, axis=1), kind="stable")
    for q in valid[order]:
        if collision_check is None or not collision_check(q):
            return q
    return None
