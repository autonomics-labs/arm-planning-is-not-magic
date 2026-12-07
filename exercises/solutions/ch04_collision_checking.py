"""REFERENCE SOLUTION. Chapter 04 — Collision checking: how close is a capsule to a sphere?

The repo models each arm link as a capsule: a segment p1-p2 "inflated" by a radius.
A capsule and a sphere overlap when the shortest distance between the capsule's
segment and the sphere's center is smaller than the sum of the two radii.
(docs/04_collision_checking.md, section 4.3)

Run the checks with:  python -m exercises check 04
"""

import numpy as np


def capsule_sphere_clearance(p1, p2, capsule_radius, center, sphere_radius) -> float:
    """Return the gap between the capsule's surface and the sphere's surface.

    Positive: they are apart by that distance. Zero: touching. Negative: overlapping.

    Hint: find the point on segment p1-p2 closest to `center` (project, then clamp the
    parameter to [0, 1]), measure the distance, then subtract both radii.
    Careful with a zero-length segment (p1 == p2): then the capsule is a sphere.
    """
    p1, p2, center = (np.asarray(v, dtype=float) for v in (p1, p2, center))
    axis = p2 - p1
    length_sq = float(np.dot(axis, axis))
    t = 0.0 if length_sq == 0.0 else np.clip(np.dot(center - p1, axis) / length_sq, 0.0, 1.0)
    closest = p1 + t * axis
    return float(np.linalg.norm(center - closest)) - capsule_radius - sphere_radius


def capsule_hits_sphere(p1, p2, capsule_radius, center, sphere_radius) -> bool:
    """True when the capsule and the sphere touch or overlap."""
    return capsule_sphere_clearance(p1, p2, capsule_radius, center, sphere_radius) <= 0.0
