"""REFERENCE SOLUTION. Chapter 01 — Configuration space: a configuration collides if ANY part of the arm does.

A planar two-link arm has its base at the origin. Joint angles (theta1, theta2) give
    elbow = l1 * (cos theta1, sin theta1)
    tip   = elbow + l2 * (cos(theta1 + theta2), sin(theta1 + theta2))
A configuration is in C_obs if *either link* touches the obstacle, not just the tip.
Checking only the tip is the classic mistake: it draws C-obstacles far too small.

Run the checks with:  python -m exercises check 01
"""

import numpy as np


def point_to_segment_distance(p, a, b) -> float:
    """Distance from point p to the segment a-b (given, use it)."""
    p, a, b = (np.asarray(v, dtype=float) for v in (p, a, b))
    ab = b - a
    t = 0.0 if not ab.any() else np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def arm_hits_circle(theta1, theta2, center, radius, l1=1.0, l2=1.0) -> bool:
    """Return True if either link of the arm touches the circle (distance <= radius).

    Hint: compute the elbow and tip positions, then use point_to_segment_distance()
    for link 1 (origin -> elbow) and link 2 (elbow -> tip).
    """
    elbow = l1 * np.array([np.cos(theta1), np.sin(theta1)])
    tip = elbow + l2 * np.array([np.cos(theta1 + theta2), np.sin(theta1 + theta2)])
    return (point_to_segment_distance(center, [0.0, 0.0], elbow) <= radius
            or point_to_segment_distance(center, elbow, tip) <= radius)
