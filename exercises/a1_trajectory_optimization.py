"""Appendix A1 — Trajectory optimisation: CHOMP's obstacle cost.

CHOMP (planners/chomp.py) prices every point along the arm by its clearance c, the distance from its capsule to
the nearest obstacle (negative: inside). With a margin epsilon (docs/A1, section 2):

    cost(c) = 0                              if c >= epsilon     (far enough: free)
            = (c - epsilon)**2 / (2 epsilon)  if 0 <= c < epsilon  (inside the margin: a gentle push)
            = epsilon / 2 - c                if c < 0            (in collision: a steady push out)

The optimiser never sees the cost itself, only its SLOPE d cost / d c: through chapter 02's Jacobian, the slope
says which way each joint should turn. Write both. The checks then plug your function into the real CHOMP and
plan demo 00 with it.

Run the checks with:  python -m exercises check A1
"""


def obstacle_cost(clearance, epsilon):
    """Return ``(cost, slope)`` for a NumPy array of clearances [m]: two arrays of the same shape.

    Hint: np.where(condition, a, b) picks a or b element by element; nest two of them for the three cases.
    The slope is the derivative of each case: 0, (c - epsilon) / epsilon, and -1.
    """
    raise NotImplementedError("TODO: implement obstacle_cost()")
