"""Chapter 11 (optional) — Constrained motion: shortcutting that stays on the constraint.

Chapter 06's shortcut joins two waypoints with a straight joint-space edge if that edge is collision-free. On a
constrained path (keep the cup upright, keep the tray at one height) that is not enough: every state was on the
constraint surface, but a straight edge between two distant states can leave it. Demo 11 measures a tray path whose
height error grows from 0.09 mm to tens of millimetres after an ordinary shortcut.

Write the version that knows the constraint. ``error(q)`` returns the constraint's values F(q), all zero when the
constraint holds (e.g. ``core.cartesian.upright_at_height(robot, 0.30)``).

Run the checks with:  python -m exercises check 11
"""

import numpy as np  # noqa: F401  (you will want it)


def edge_on_manifold(qa, qb, error, tolerance, samples=20):
    """True if every point of the straight edge qa -> qb keeps |F(q)| <= tolerance (every value of F).

    qa, qb:    joint configurations (NumPy arrays)
    error:     function q -> array of constraint values F(q)
    tolerance: the largest |F| allowed anywhere on the edge
    samples:   check the points qa + (qb - qa) * k / samples for k = 0 .. samples

    Hint: np.abs(error(q)).max() is the worst constraint violation at q.
    """
    raise NotImplementedError("TODO: implement edge_on_manifold()")


def shortcut_on_manifold(path, error, tolerance, samples=20):
    """Chapter 06's greedy shortcut, but an edge may only be used if it stays on the constraint.

    From waypoint i, jump to the FARTHEST waypoint j > i whose edge path[i] -> path[j] passes
    edge_on_manifold(...). Keep the start and the goal, keep waypoints in their original order, and never invent
    new ones. (path[i] -> path[i + 1] always counts as allowed: the planner produced it.)

    Returns the shortened list of waypoints.
    """
    raise NotImplementedError("TODO: implement shortcut_on_manifold()")
