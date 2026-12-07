"""Checks for exercises/ch04_collision_checking.py"""

import numpy as np
import pytest

from exercises import load

ex = load("04")


def test_sphere_beside_the_middle_of_the_capsule():
    # Segment along x from 0 to 2; sphere center 1 above its middle.
    gap = ex.capsule_sphere_clearance([0, 0, 0], [2, 0, 0], 0.1, [1, 1, 0], 0.2)
    assert gap == pytest.approx(0.7), \
        "Closest point is the segment's middle (1, 0, 0): gap = 1 - 0.1 - 0.2 = 0.7."


def test_sphere_beyond_the_end_uses_the_endpoint():
    gap = ex.capsule_sphere_clearance([0, 0, 0], [2, 0, 0], 0.1, [5, 0, 0], 0.2)
    assert gap == pytest.approx(2.7), (
        "The sphere is past p2, so the closest point is p2 itself (clamp t to [0, 1]): "
        "gap = 3 - 0.1 - 0.2 = 2.7."
    )


def test_overlap_is_negative():
    gap = ex.capsule_sphere_clearance([0, 0, 0], [2, 0, 0], 0.1, [1, 0.15, 0], 0.2)
    assert gap == pytest.approx(-0.15), "Overlapping shapes have a negative gap: 0.15 - 0.3."
    assert ex.capsule_hits_sphere([0, 0, 0], [2, 0, 0], 0.1, [1, 0.15, 0], 0.2)


def test_zero_length_capsule_is_a_sphere():
    gap = ex.capsule_sphere_clearance([1, 1, 1], [1, 1, 1], 0.5, [1, 1, 3], 0.5)
    assert gap == pytest.approx(1.0), \
        "p1 == p2: the capsule is a sphere of radius 0.5. Don't divide by a zero length."


def test_matches_dense_sampling_along_random_segments():
    rng = np.random.default_rng(4)
    for _ in range(100):
        p1, p2, center = rng.uniform(-1, 1, size=(3, 3))
        s = np.linspace(0, 1, 2001)[:, None]
        sampled = np.min(np.linalg.norm(p1 + s * (p2 - p1) - center, axis=1)) - 0.05 - 0.1
        gap = ex.capsule_sphere_clearance(p1, p2, 0.05, center, 0.1)
        assert gap == pytest.approx(sampled, abs=2e-3), "Your gap disagrees with brute-force sampling."
        assert gap <= sampled + 1e-9, "Exact distance can't be larger than a sampled one."
