"""Checks for exercises/ch07_path_vs_trajectory.py"""

import numpy as np
import pytest

from exercises import load

ex = load("07")


def test_long_move_is_a_trapezoid():
    # Ramps: 1 s each, covering 0.5 rad each. Cruise the remaining 3 rad at 1 rad/s: 3 s.
    assert ex.rest_to_rest_duration(4.0, v_max=1.0, a_max=1.0) == pytest.approx(5.0), \
        "Trapezoid: 1 s up + 3 s cruise + 1 s down = 5 s."


def test_short_move_is_a_triangle():
    # Never reaches v_max: accelerate over 0.25 rad (t = sqrt(0.25 * 2 / 2) = 0.5 s), then brake.
    assert ex.rest_to_rest_duration(0.5, v_max=10.0, a_max=2.0) == pytest.approx(1.0), \
        "Too short to reach v_max: the profile is a triangle, 2 * sqrt(distance / a_max)."


def test_exactly_reaching_v_max_is_continuous():
    d = 1.0**2 / 2.0  # v_max**2 / a_max: the boundary between triangle and trapezoid
    assert ex.rest_to_rest_duration(d, 1.0, 2.0) == pytest.approx(1.0), \
        "At the boundary both formulas must agree (no jump in duration)."


def test_zero_distance_takes_no_time():
    assert ex.rest_to_rest_duration(0.0, 1.0, 1.0) == 0.0


def test_matches_toppra_on_a_straight_path():
    from parameterization import ToppraTimeParameterizer

    for distance in [0.3, 1.0, 2.5]:
        t, _ = ToppraTimeParameterizer(np.ones(1) * 1.2, np.ones(1) * 0.8).compute([[0.0], [distance]])
        assert ex.rest_to_rest_duration(distance, 1.2, 0.8) == pytest.approx(t[-1], rel=0.02), (
            f"TOPP-RA needs {t[-1]:.3f} s for {distance} rad. On a straight line it computes exactly "
            "this bang-coast-bang profile, so your formula should agree."
        )
