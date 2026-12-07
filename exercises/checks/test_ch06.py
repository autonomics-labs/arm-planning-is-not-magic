"""Checks for exercises/ch06_path_smoothing.py"""

import numpy as np

from exercises import load

ex = load("06")

ZIGZAG = [np.array(p, dtype=float) for p in
          [[0, 0], [1, 1], [2, 0], [3, 1], [4, 0], [5, 1], [6, 0]]]


def _wall_free(qa, qb):
    """A thin wall at x = 3 for y < 0.8: a straight edge may only cross x = 3 above it."""
    if (qa[0] - 3) * (qb[0] - 3) > 0:  # both on the same side
        return True
    if qa[0] == qb[0]:
        return qa[1] >= 0.8 and qb[1] >= 0.8
    t = (3 - qa[0]) / (qb[0] - qa[0])
    return qa[1] + t * (qb[1] - qa[1]) >= 0.8


def test_an_empty_world_needs_only_start_and_goal():
    result = ex.shortcut(ZIGZAG, lambda qa, qb: True)
    assert len(result) == 2, "With no obstacles, the start can see the goal directly."
    np.testing.assert_array_equal(result[0], ZIGZAG[0])
    np.testing.assert_array_equal(result[-1], ZIGZAG[-1])


def test_a_wall_keeps_the_waypoint_needed_to_get_over_it():
    result = ex.shortcut(ZIGZAG, _wall_free)
    for qa, qb in zip(result, result[1:]):
        assert _wall_free(qa, qb), f"The edge {qa} -> {qb} crosses the wall."
    assert any(np.array_equal(q, [3, 1]) for q in result), "Only (3, 1) gets over the wall: keep it."
    assert len(result) == 3, "Greedy shortcutting should need just start -> (3, 1) -> goal here."


def test_keeps_original_waypoints_in_order():
    result = ex.shortcut(ZIGZAG, _wall_free)
    indices = [next(i for i, p in enumerate(ZIGZAG) if np.array_equal(p, q)) for q in result]
    assert indices == sorted(indices), "Shortcutting must keep waypoints in their original order."
    assert indices[0] == 0 and indices[-1] == len(ZIGZAG) - 1, "Keep the start and the goal."


def test_never_shorter_than_needed_when_nothing_can_be_skipped():
    def neighbours_only(qa, qb):
        return np.linalg.norm(qb - qa) < 1.5  # only adjacent zig-zag points are close enough
    result = ex.shortcut(ZIGZAG, neighbours_only)
    assert len(result) == len(ZIGZAG), "No shortcut is free here, so the path must stay as it was."
