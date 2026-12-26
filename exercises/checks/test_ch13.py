"""Checks for exercises/ch13_informed_rrt_star.py"""

import importlib

import numpy as np
import pytest

from exercises import check_rng, load
from planners import rrt_star

ex = load("13")
demo13 = importlib.import_module("demos.13_informed_rrt_star")


def _problem(rng, n):
    q_start, q_goal = rng.uniform(-1, 1, n), rng.uniform(-1, 1, n)
    return q_start, q_goal, float(np.linalg.norm(q_goal - q_start))


def test_every_sample_is_inside_the_ellipsoid():
    rng = check_rng(0)
    q_start, q_goal, c_min = _problem(rng, 6)
    c_best = 1.8 * c_min
    for _ in range(2000):
        x = ex.informed_sample(q_start, q_goal, c_best, rng)
        total = np.linalg.norm(x - q_start) + np.linalg.norm(x - q_goal)
        assert total <= c_best + 1e-9, (
            f"A sample is {total:.3f} from the two foci in total, more than c_best = {c_best:.3f}: "
            "check the radii (c_best / 2 along the line, sqrt(c_best**2 - c_min**2) / 2 across) and the rotation."
        )


def test_samples_are_centred_on_the_midpoint_and_fill_the_ellipsoid():
    rng = check_rng(1)
    q_start, q_goal, c_min = _problem(rng, 6)
    c_best = 2.0 * c_min
    pts = np.array([ex.informed_sample(q_start, q_goal, c_best, rng) for _ in range(3000)])
    np.testing.assert_allclose(pts.mean(axis=0), (q_start + q_goal) / 2, atol=0.06 * c_best,
                               err_msg="The samples' mean should be the midpoint of start and goal: add it back.")
    along = (pts - (q_start + q_goal) / 2) @ ((q_goal - q_start) / c_min)
    assert along.max() > 0.8 * c_best / 2 and along.min() < -0.8 * c_best / 2, (
        "The samples should reach almost c_best / 2 from the midpoint along the start-goal line."
    )


def test_samples_are_uniform_in_the_ellipsoid():
    # In 2-D, a quarter of a uniform disc lies within half its radius: scale a point by U**(1/n), not by U.
    rng = check_rng(2)
    q_start, q_goal = np.array([0.0, 0.0]), np.array([2.0, 1.0])
    c_best = 3.5
    c_min = float(np.linalg.norm(q_goal - q_start))
    pts = np.array([ex.informed_sample(q_start, q_goal, c_best, rng) for _ in range(4000)])
    radii = np.array([c_best / 2, np.sqrt(c_best**2 - c_min**2) / 2])
    local = (pts - (q_start + q_goal) / 2) @ ex.rotation_to_axis((q_goal - q_start) / c_min) / radii
    inner = float(np.mean(np.linalg.norm(local, axis=1) <= 0.5))
    assert inner == pytest.approx(0.25, abs=0.03), (
        f"{inner:.2f} of the samples are in the inner half-size ellipse; a uniform sampler gives 0.25. "
        "Use unit_ball_sample, which already puts points at the right radius."
    )


def test_a_cost_equal_to_the_straight_line_gives_points_on_the_line():
    rng = check_rng(3)
    q_start, q_goal, c_min = _problem(rng, 4)
    for _ in range(20):
        x = ex.informed_sample(q_start, q_goal, c_min, rng)
        assert np.all(np.isfinite(x)), "c_best == c_min makes the ellipsoid a line segment: no NaN allowed."
        assert np.linalg.norm(x - q_start) + np.linalg.norm(x - q_goal) == pytest.approx(c_min, abs=1e-9)


def test_inputs_are_not_modified_and_the_shape_is_right():
    q_start, q_goal = np.array([0.0, 0.0, 0.0]), np.array([1.0, 2.0, 2.0])
    x = ex.informed_sample(q_start, q_goal, 4.0, check_rng(4))
    assert np.shape(x) == (3,), "Return one configuration, an array of shape (dof,)."
    np.testing.assert_array_equal(q_start, [0.0, 0.0, 0.0], err_msg="informed_sample() changed q_start in place.")
    np.testing.assert_array_equal(q_goal, [1.0, 2.0, 2.0], err_msg="informed_sample() changed q_goal in place.")


def test_plugged_into_rrt_star_it_beats_uniform_samples_on_the_ur5():
    # Demo 00's scene, joints limited to one turn; 800 iterations each, three seeds. With the reference sampler the
    # median path is 4.36 rad against 6.24 for uniform samples.
    space = demo13.make_space(full=False)
    q_start, q_goal = demo13.demo00.Q_START, demo13.demo00.Q_GOAL
    lower, upper = space.lower, space.upper

    def yours(rng, c_best):
        for _ in range(100):
            q = ex.informed_sample(q_start, q_goal, c_best, rng)
            if np.all(q >= lower) and np.all(q <= upper):
                return q
        return space.sample_uniform(rng)

    final = {"yours": [], "uniform": []}
    for seed in (1, 2, 3):
        for name, sampler in (("yours", yours), ("uniform", None)):
            _, stats = rrt_star(space, q_start, q_goal, seed=seed, max_iters=800, timeout=120, anytime=True,
                                sampler=sampler)
            final[name].append(stats["history"][-1][3])
    assert np.median(final["yours"]) < np.median(final["uniform"]) - 0.3, (
        f"With your sampler the median path is {np.median(final['yours']):.2f} rad, uniform samples give "
        f"{np.median(final['uniform']):.2f}. Informed samples should find shorter paths in the same iterations."
    )
