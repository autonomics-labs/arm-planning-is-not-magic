"""Checks for exercises/ch08_toppra.py"""

import numpy as np
import pytest

from exercises import load

ex = load("08")


def test_a_tight_circle_is_limited_by_acceleration():
    assert ex.slowest_speed_on_circle(0.5, v_max=1.0, a_max=1.0) == pytest.approx(0.5**0.5), \
        "Radius 0.5 and a_max 1 allow only sqrt(1 * 0.5) = 0.707 rad/s, below v_max."


def test_a_wide_circle_is_limited_by_velocity():
    assert ex.slowest_speed_on_circle(4.0, v_max=1.0, a_max=1.0) == pytest.approx(1.0), \
        "Curvature would allow 2 rad/s here, but v_max = 1 rad/s caps it."


@pytest.mark.parametrize("radius, v_max, a_max", [(0.5, 1.0, 1.0), (0.2, 1.0, 2.0), (1.0, 0.5, 4.0)])
def test_matches_toppra_going_round_a_circle(radius, v_max, a_max):
    from parameterization import ToppraTimeParameterizer

    theta = np.linspace(0, 6 * np.pi, 600)  # three laps, so the middle lap is far from start and stop
    circle = np.column_stack([radius * np.cos(theta), radius * np.sin(theta)])
    t, q = ToppraTimeParameterizer(np.full(2, v_max), np.full(2, a_max), n_samples=3000).compute(circle)
    speed = np.linalg.norm(np.diff(q, axis=0), axis=1) / np.diff(t)
    slowest = speed[len(speed) // 3: 2 * len(speed) // 3].min()
    assert ex.slowest_speed_on_circle(radius, v_max, a_max) == pytest.approx(slowest, rel=0.02), (
        f"TOPP-RA's slowest speed on the middle lap is {slowest:.3f} rad/s. "
        "Did you take the smaller of v_max and sqrt(a_max * radius)?"
    )
