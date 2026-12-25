"""CHOMP (planners/chomp.py, appendix A1): its geometry and gradients against the course's own checker.

The oracles are the slow, obviously right methods: the checker's distances, finite differences, and the
checker run every 0.01 rad along a path. CHOMP may only call a path collision-free if that last one agrees.
"""

import importlib

import numpy as np
import pytest

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import HealthCheck, assume, given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

from core.collision_manager import Box, Cylinder, Sphere, segment_segment_distance  # noqa: E402
from core.robot_model import UR5RobotModel  # noqa: E402
from planners.chomp import (  # noqa: E402
    ChompPlanner,
    ObstacleCost,
    chomp,
    closest_points,
    hinge_cost,
    path_is_free,
    resample,
    shape_signed_distance,
)

FAST = settings(max_examples=100, suppress_health_check=[HealthCheck.too_slow])
demo00 = importlib.import_module("demos.00_start_here")
ROBOT = UR5RobotModel()
CHECKER = demo00.SCENE.apply_collision(ROBOT)
COST = ObstacleCost(CHECKER)

coordinate = st.floats(-1, 1)
point = st.tuples(coordinate, coordinate, coordinate).map(np.array)
configuration = st.lists(st.floats(-np.pi, np.pi), min_size=6, max_size=6).map(np.array)
SHAPES = [Box(np.array([0.1, 0.2, 0.3]), np.array([0.2, 0.1, 0.4])), Sphere(np.array([0.0, 0.0, 0.5]), 0.1),
          Cylinder(np.array([0.3, -0.2, 0.2]), 0.08, 0.3)]


@FAST
@given(st.lists(point, min_size=1, max_size=20).map(np.array))
def test_signed_distance_is_the_checkers_distance_outside_and_negative_inside(points):
    for shape in SHAPES:
        d, grad = shape_signed_distance(shape, points)
        outside = d > 0
        np.testing.assert_allclose(d[outside], shape.distance_to_points(points[outside]), atol=1e-12)
        assert np.all(shape.distance_to_points(points[~outside]) <= 1e-12)          # on a face: 0 up to rounding
        np.testing.assert_allclose(np.linalg.norm(grad, axis=1), 1.0, atol=1e-12)


@FAST
@given(point, point, point, point, st.sampled_from(["segments", "first is a point", "both points"]))
def test_closest_points_give_the_checkers_segment_distance(p1, q1, p2, q2, kind):
    if kind != "segments":
        q1 = p1.copy()
    if kind == "both points":
        q2 = p2.copy()
    c1, c2 = closest_points(p1[None], q1[None], p2[None], q2[None])
    assert np.linalg.norm(c1 - c2) == pytest.approx(segment_segment_distance(p1, q1, p2, q2), abs=1e-9)


def test_hinge_cost_is_continuous_and_its_slope_is_its_derivative():
    c, h = np.linspace(-0.2, 0.2, 2001), 1e-7
    cost, slope = hinge_cost(c, 0.05)
    numeric = (hinge_cost(c + h, 0.05)[0] - hinge_cost(c - h, 0.05)[0]) / (2 * h)
    np.testing.assert_allclose(slope, numeric, atol=1e-5)
    assert np.max(np.abs(np.diff(cost))) < 1e-3                       # no jumps on a 0.2 mm grid


@settings(max_examples=25, deadline=None)
@given(st.lists(configuration, min_size=1, max_size=4).map(np.array))
def test_analytic_gradient_matches_finite_differences(path):
    """Chapter 02's Jacobian, z_j x (p - o_j), through obstacles, floor and self-collision.

    Where two checked capsules are parallel and within the self-collision margin (e.g. q = 0, the arm stretched
    out), their closest points aren't unique and the cost has a kink: CHOMP takes one side of it. Skipped.
    """
    body = COST.body
    a, b = body.pair_a, body.pair_b
    for q in path:
        points = body.locate(q)[0][0]
        d1, d2 = points[body.last[a]] - points[body.first[a]], points[body.last[b]] - points[body.first[b]]
        sine = np.linalg.norm(np.cross(d1, d2), axis=1) / (np.linalg.norm(d1, axis=1) * np.linalg.norm(d2, axis=1))
        c1, c2 = closest_points(points[body.first[a]], points[body.last[a]], points[body.first[b]], points[body.last[b]])
        near = np.linalg.norm(c1 - c2, axis=1) - body.capsule_radius[a] - body.capsule_radius[b] < COST.self_epsilon
        assume(not np.any(near & (sine < 1e-3)))
    _, gradient = COST.gradient(path)
    h = 1e-6
    for w, q in enumerate(path):
        numeric = [(COST(q + h * e) - COST(q - h * e)) / (2 * h) for e in np.eye(6)]
        np.testing.assert_allclose(gradient[w], numeric, atol=1e-5 * max(1.0, np.abs(numeric).max()))


def test_body_points_cover_every_capsule_and_follow_forward_kinematics():
    q = np.array([0.3, -1.0, 1.2, -0.4, 0.7, 0.2])
    points = COST.body.locate(q)[0][0]
    starts, ends = ROBOT.capsule_segments(q)
    np.testing.assert_allclose(points[COST.body.first], starts, atol=1e-12)
    np.testing.assert_allclose(points[COST.body.last], ends, atol=1e-12)
    assert len(COST.body.first) == len(starts) == 14                  # 8 chain capsules + 6 housings (#86)


def test_resample_keeps_the_ends_exactly():
    path = np.array([demo00.Q_START, demo00.Q_START + 0.3, demo00.Q_GOAL])
    out = resample(path, 17)
    assert len(out) == 17
    np.testing.assert_array_equal(out[0], path[0])
    np.testing.assert_array_equal(out[-1], path[-1])


def test_demo00_solved_with_fixed_ends_and_a_shorter_path_than_the_detour():
    result = chomp(CHECKER, demo00.Q_START, demo00.Q_GOAL, iterations=100)
    assert result.collision_free
    np.testing.assert_array_equal(result.path[0], demo00.Q_START)
    np.testing.assert_array_equal(result.path[-1], demo00.Q_GOAL)
    assert path_is_free(CHECKER, result.path, 0.01)
    assert result.cost_history[-1] < result.cost_history[0]
    lower, upper = ROBOT.joint_limits()
    assert np.all(result.path >= lower) and np.all(result.path <= upper)


def test_success_is_only_claimed_when_the_checker_agrees():
    """Too few waypoints: every waypoint is clear, but the straight segments between them cut through (A1's
    Break it). The optimiser's own cost is small; the checker, run every 0.01 rad, says no."""
    planner = ChompPlanner(CHECKER, waypoints=8, iterations=200)
    assert planner.plan(demo00.Q_START, demo00.Q_GOAL) is None
    result = planner.last_result
    assert not result.collision_free
    assert all(not CHECKER.in_collision(q) for q in result.path)       # the waypoints themselves are free


def test_too_few_waypoints_is_a_clear_error_not_a_crash():
    with pytest.raises(ValueError, match="at least 3 waypoints"):
        chomp(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=2)
    assert len(chomp(CHECKER, demo00.Q_START, demo00.Q_GOAL, waypoints=3, iterations=5).path) == 3


# --- ObstacleCost.cost and .rows (chapter 14): the same numbers, without or before the sum -----------------------------

@settings(max_examples=25, deadline=None, suppress_health_check=[HealthCheck.too_slow])
@given(st.lists(configuration, min_size=1, max_size=3))
def test_cost_and_rows_agree_with_gradient_exactly(path):
    path = np.array(path)
    costs, gradient = COST.gradient(path)
    np.testing.assert_array_equal(COST.cost(path), costs)
    clearance, jacobian, margin = COST.rows(path)
    n_points = len(COST.body.radius)
    slope = np.concatenate((hinge_cost(clearance[:, :n_points], COST.epsilon)[1],
                            hinge_cost(clearance[:, n_points:], COST.self_epsilon)[1]), axis=1)
    np.testing.assert_allclose(np.einsum("wr,wrj->wj", slope, jacobian), gradient, rtol=1e-9, atol=1e-9)
    assert margin.shape == (clearance.shape[1],)


def test_rows_jacobian_matches_finite_differences():
    rng = np.random.default_rng(3)
    q = rng.uniform(-1.0, 1.0, 6)
    clearance, jacobian, _ = COST.rows(q[None])
    h = 1e-6
    for j in range(6):
        step = np.zeros(6)
        step[j] = h
        numeric = (COST.rows((q + step)[None])[0] - COST.rows((q - step)[None])[0]) / (2 * h)
        np.testing.assert_allclose(jacobian[0, :, j], numeric[0], atol=1e-4,
                                   err_msg=f"Jacobian column {j} disagrees with finite differences.")


def test_a1_demo_budget_flag_leaves_the_default_run_unchanged(monkeypatch):
    """--budget is additive: no flag still runs ``compare``, and --budget runs only ``budget``."""
    import sys

    demo = importlib.import_module("demos.A1_chomp_ur5")
    for argv, expected in ((["A1_chomp_ur5.py"], "compare"), (["A1_chomp_ur5.py", "--budget"], "budget")):
        called = []
        for name in ("compare", "budget", "sweep"):
            monkeypatch.setattr(demo, name, lambda *a, name=name: called.append(name))
        monkeypatch.setattr(sys, "argv", argv)
        demo.main()
        assert called == [expected]
