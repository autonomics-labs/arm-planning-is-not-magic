"""REFERENCE SOLUTION. Chapter 15 — Production speed: check many configurations in one call.

A planner asks "is this configuration free?" thousands of times. Asking once per configuration pays NumPy's
per-call cost every time; asking for a whole batch pays it once. Two small functions show both halves:
the maths of a batch (a capsule against a sphere, for B configurations at once) and the control flow of a batch
(an edge checked in two chunks, so that a blocked edge still stops early).
(docs/15_production_speed.md)

Run the checks with:  python -m exercises check 15
"""

import numpy as np


def capsules_hit_sphere_batch(p1, p2, radii, center, sphere_radius) -> np.ndarray:
    """For each of B configurations: does any capsule touch or overlap the sphere?

    p1, p2: arrays of shape (B, K, 3), the two ends of each of K capsule axes in each of B configurations.
    radii: shape (K,), one radius per capsule. center: shape (3,), sphere_radius: a float.
    Return a bool array of shape (B,): True where at least one capsule's surface reaches the sphere's surface.

    No Python loop over B or K: that is the point. Do ch04's `capsule_sphere_clearance` with a leading axis
    (project the centre onto each segment, clamp the parameter to [0, 1], measure), then `.any(axis=-1)`.
    Careful with a zero-length capsule (p1 == p2): dividing by its squared length is 0/0. Treat it as a sphere.
    """
    p1, p2 = np.asarray(p1, dtype=float), np.asarray(p2, dtype=float)
    axis = p2 - p1
    length_sq = (axis * axis).sum(axis=-1)
    along = ((np.asarray(center, dtype=float) - p1) * axis).sum(axis=-1) / np.where(length_sq > 0.0, length_sq, 1.0)
    closest = p1 + np.clip(along, 0.0, 1.0)[..., None] * axis                 # a zero-length capsule: closest = p1
    gap = np.linalg.norm(closest - center, axis=-1) - np.asarray(radii, dtype=float) - sphere_radius
    return (gap <= 0.0).any(axis=-1)


def bisection_order(n) -> list:
    """Indices 0..n-1 in the order the course's planners check an edge's samples: the middle first, then the
    middles of each half, and so on. A blocked edge is usually blocked somewhere in the middle, so this finds out
    after few checks. (Given: you don't write this one.)"""
    order, queue = [], [(0, n - 1)]
    for lo, hi in queue:
        if lo <= hi:
            mid = (lo + hi) // 2
            order.append(mid)
            queue += [(lo, mid - 1), (mid + 1, hi)]
    return order


def edge_free_chunked(check_batch, q_from, q_to, step, first=4) -> bool:
    """Is the straight edge q_from -> q_to free? Ask `check_batch` at most twice.

    check_batch(Q) takes an array of shape (n, dof) and returns a bool array of shape (n,): True where that
    configuration is free. It is the batch checker you are given; each call has a fixed cost plus a cost per row.

    The samples are q_from + alpha * (q_to - q_from) at n + 1 evenly spaced alphas from 0 to 1, with
    n = ceil(distance / step), as in `JointStateSpace.discretize` (a zero-length edge has nothing to check: it is
    free, without a call). q_from is already known to be free: do not check it.
    Order the rest as the planners do: the end sample (alpha = 1) first, then the interior samples 1..n-1
    in `bisection_order`. Then:
      call 1 checks the first `first` of those samples, so a blocked edge returns False after only that much work;
      call 2 checks all the others at once (skip it when there are none).
    Return True only if every sample came back free.
    """
    q_from, q_to = np.asarray(q_from, dtype=float), np.asarray(q_to, dtype=float)
    distance = float(np.linalg.norm(q_to - q_from))
    n = int(np.ceil(distance / step)) if distance > 0.0 else 0
    if n < 1:
        return True
    samples = q_from + np.linspace(0.0, 1.0, n + 1)[:, None] * (q_to - q_from)
    order = [n] + [1 + i for i in bisection_order(n - 1)]                    # the end, then the interior samples
    for chunk in (order[:first], order[first:]):
        if chunk and not check_batch(samples[chunk]).all():
            return False
    return True
