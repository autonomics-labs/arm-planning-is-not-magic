"""REFERENCE SOLUTION. Chapter 13 — Informed RRT*: sample only where a shorter path can still be.

Once RRT* has a path of length c_best, every point x of a SHORTER path satisfies

    |x - q_start| + |x - q_goal|  <=  c_best,

because a path through x is at least that long (the triangle inequality). That set is an ellipsoid whose foci are
the start and the goal. It is c_best / 2 long along the start-goal line, and sqrt(c_best**2 - c_min**2) / 2 wide in
every other direction, where c_min = |q_goal - q_start| is the straight-line distance. Sampling inside it, and
nowhere else, is the whole idea of Informed RRT* (docs/13).

Your task: draw one point uniformly from that ellipsoid. A point in the unit ball, stretched to the ellipsoid's
radii, turned to point along the start-goal line, and moved to the midpoint, is uniform in the ellipsoid.

Run the checks with:  python -m exercises check 13
"""

import numpy as np


def unit_ball_sample(n, rng) -> np.ndarray:
    """A point drawn uniformly from the unit ball in n dimensions (given: you don't write this one)."""
    x = rng.standard_normal(n)
    return x * (rng.random() ** (1.0 / n) / np.linalg.norm(x))


def rotation_to_axis(axis) -> np.ndarray:
    """An orthogonal matrix R with R @ [1, 0, ..., 0] == axis, for a unit vector `axis` (given)."""
    n = len(axis)
    e1 = np.zeros(n)
    e1[0] = 1.0
    v = e1 - axis
    if v @ v < 1e-18:
        return np.eye(n)
    return np.eye(n) - 2.0 * np.outer(v, v) / (v @ v)


def informed_sample(q_start, q_goal, c_best, rng) -> np.ndarray:
    """Return one point drawn uniformly from {x : |x - q_start| + |x - q_goal| <= c_best}.

    q_start, q_goal: configurations, arrays of shape (dof,), not equal
    c_best: cost of the best path so far, at least |q_goal - q_start|
    rng: a numpy Generator; use it for every random number

    Hint: the radii are an array of length dof: c_best / 2 first, then sqrt(c_best**2 - c_min**2) / 2 for the rest.
    Scale the unit-ball point by them, rotate it with rotation_to_axis(unit vector from start to goal), then add the
    midpoint of start and goal. Don't change q_start or q_goal.
    """
    q_start, q_goal = np.asarray(q_start, dtype=float), np.asarray(q_goal, dtype=float)
    n = len(q_start)
    c_min = float(np.linalg.norm(q_goal - q_start))
    c_best = max(float(c_best), c_min)
    radii = np.full(n, np.sqrt(max(c_best**2 - c_min**2, 0.0)) / 2.0)
    radii[0] = c_best / 2.0
    rotation = rotation_to_axis((q_goal - q_start) / c_min)
    return (q_start + q_goal) / 2.0 + rotation @ (radii * unit_ball_sample(n, rng))
