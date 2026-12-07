"""Property-based tests for time parameterization: TOPP-RA and Ruckig (Hypothesis)."""

import numpy as np
import pytest

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
import toppra.algorithm as algo  # noqa: E402
import toppra.constraint as constraint  # noqa: E402
from hypothesis import HealthCheck, assume, given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

from parameterization.ruckig_parameterization import RuckigTimeParameterizer  # noqa: E402
from parameterization.toppra_parameterization import (  # noqa: E402
    GRID_STEP,
    ToppraTimeParameterizer,
    _spline_near_polyline,
)

FAST = settings(max_examples=150,
                suppress_health_check=[HealthCheck.too_slow, HealthCheck.filter_too_much])
DOF = 3

joint_values = st.lists(st.floats(-3, 3), min_size=DOF, max_size=DOF)
paths = st.lists(joint_values, min_size=2, max_size=6).map(np.array)
limits = st.lists(st.floats(0.2, 4.0), min_size=DOF, max_size=DOF).map(np.array)

# Moves from radians down to below Ruckig's precision: 1e-12 rad moves used to crash it.
tiny = st.sampled_from([1e-300, 1e-40, 1e-17, 1e-16, 1e-14, 1e-12, 1e-9, 1e-6])


@st.composite
def paths_with_tiny_moves(draw):
    path = draw(paths)
    for i in draw(st.sets(st.integers(1, len(path) - 1), max_size=2)):
        path[i] = path[i - 1].copy()
        path[i][draw(st.integers(0, DOF - 1))] += draw(tiny)
    return path


@settings(FAST, max_examples=25)
@given(paths, limits, limits, st.sampled_from(["smooth", "stop_at_waypoints"]))
def test_toppra_timing_respects_limits(path, v_max, a_max, mode):
    """Times strictly increase, the ends are exact, and in "smooth" mode the joint velocity
    and acceleration limits hold at every TOPP-RA gridpoint (where TOPP-RA enforces them)."""
    assume(np.all(np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-3))
    timer = ToppraTimeParameterizer(v_max, a_max, n_samples=50, mode=mode)
    times, positions = timer.compute(list(path))
    assert times[0] == 0 and np.all(np.diff(times) > 0)
    assert np.array_equal(positions[0], path[0]) and np.array_equal(positions[-1], path[-1])
    assert np.isfinite(positions).all()
    if mode != "smooth":
        return

    # Rebuild the same TOPP-RA problem and look at the solution on its own grid.
    curve = _spline_near_polyline(path, timer.max_deviation)
    length = curve.path_interval[1]
    grid = np.linspace(0.0, length, int(np.ceil(length / GRID_STEP)) + 1)
    problem = algo.TOPPRA(
        [constraint.JointVelocityConstraint(v_max), constraint.JointAccelerationConstraint(a_max)],
        curve, gridpoints=grid, solver_wrapper="seidel", parametrizer="ParametrizeConstAccel")
    sdd, sd, _ = problem.compute_parameterization(0, 0)[:3]
    dq, ddq = curve(grid, 1), curve(grid, 2)
    velocity = dq * sd[:, None]                                       # q' * s_dot
    acceleration = dq[:-1] * sdd[:, None] + ddq[:-1] * sd[:-1, None] ** 2   # q' s_ddot + q'' s_dot^2
    assert np.all(np.abs(velocity) <= v_max * (1 + 1e-6))
    assert np.all(np.abs(acceleration) <= a_max * (1 + 1e-6))


@FAST
@given(st.one_of(paths, paths_with_tiny_moves()), limits, limits, limits,
       st.sampled_from([0.001, 0.004, 0.01, 0.1]))
def test_ruckig_timing_respects_limits(path, v_max, a_max, j_max, dt):
    """Strictly increasing times from 0, exact ends, every waypoint visited, and no sample
    interval faster on average than the velocity limit allows."""
    times, positions = RuckigTimeParameterizer(v_max, a_max, j_max).compute(list(path), dt=dt)
    assert times[0] == 0 and np.all(np.diff(times) > 0)
    assert np.array_equal(positions[0], path[0]) and np.array_equal(positions[-1], path[-1])
    for waypoint in path:   # rest-to-rest: the robot stops on every waypoint
        assert np.abs(positions - waypoint).max(axis=1).min() <= 1e-12
    if len(times) > 1:
        mean_speed = np.abs(np.diff(positions, axis=0)) / np.diff(times)[:, None]
        assert np.all(mean_speed <= v_max * (1 + 1e-6) + 1e-12)


@pytest.mark.parametrize("move", [1e-40, 1e-17, 1e-14, 1e-12])
def test_ruckig_handles_tiny_moves(move):
    """Regression (#80): a 1e-12 rad move raised RuckigError (limits scaled to 1e12), and a
    1e-17 rad one a zero-duration RuntimeError."""
    path = [[0.3, 0.0, 0.0], [0.3 + move, 0.0, 0.0], [1.0, 0.5, 0.0]]
    times, positions = RuckigTimeParameterizer(np.ones(3), np.ones(3), np.ones(3)).compute(path)
    assert np.all(np.diff(times) > 0)
    assert np.array_equal(positions[-1], path[-1])


# ---------------------------------------------------------------------------
# Invariants of the timing itself: how duration responds to the limits, and where samples lie
# ---------------------------------------------------------------------------

scales = st.floats(0.25, 4.0)
moving_paths = paths.filter(lambda p: np.all(np.abs(np.diff(p, axis=0)).max(axis=1) > 1e-3))


def _on_segments(path, positions):
    """Largest distance of any sample from its own segment, and the most any sample steps back
    along it. Rest-to-rest timing visits every waypoint exactly, which splits the samples."""
    cuts, start = [0], 0
    for waypoint in path[1:]:
        start += int(np.flatnonzero(np.all(positions[start:] == waypoint, axis=1))[0])
        cuts.append(start)
    off_path, step_back = 0.0, 0.0
    for a, b, lo, hi in zip(path, path[1:], cuts, cuts[1:]):
        chord = b - a
        progress = (positions[lo:hi + 1] - a) @ chord / (chord @ chord)
        gaps = positions[lo:hi + 1] - (a + progress[:, None] * chord)
        off_path = max(off_path, np.linalg.norm(gaps, axis=1).max())
        step_back = min(step_back, np.diff(progress).min(initial=0.0))
    return off_path, step_back


@settings(FAST, max_examples=60)
@given(moving_paths, limits, limits, limits, scales, st.sampled_from([0.001, 0.01, 0.05]))
def test_ruckig_duration_scaling_and_shape(path, v_max, a_max, j_max, k, dt):
    """Time scaling: limits k*v, k^2*a, k^3*j give exactly 1/k the duration. Looser limits are
    never slower, dt only sets the sampling (not the motion), and the robot stays on each
    straight segment without ever moving back along it."""
    times, positions = RuckigTimeParameterizer(v_max, a_max, j_max).compute(list(path), dt=dt)
    duration = times[-1]
    faster = RuckigTimeParameterizer(k * v_max, k**2 * a_max, k**3 * j_max).compute(list(path), dt=dt)[0]
    assert abs(faster[-1] * k - duration) <= 1e-9 * duration
    looser = RuckigTimeParameterizer(1.5 * v_max, 1.2 * a_max, 1.1 * j_max).compute(list(path), dt=dt)[0]
    assert looser[-1] <= duration * (1 + 1e-12)
    resampled = RuckigTimeParameterizer(v_max, a_max, j_max).compute(list(path), dt=0.003)[0]
    assert abs(resampled[-1] - duration) <= 1e-12 * duration
    off_path, step_back = _on_segments(path, positions)
    assert off_path <= 1e-9 and step_back >= -1e-9


@settings(FAST, max_examples=10)
@given(paths.filter(lambda p: np.all(np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-2)),
       limits, limits, scales, st.sampled_from(["smooth", "stop_at_waypoints"]))
def test_toppra_duration_scaling_and_shape(path, v_max, a_max, k, mode):
    """Time scaling: limits k*v, k^2*a give 1/k the duration (to the solver's 1e-4). Looser
    limits are never slower. "stop_at_waypoints" stays on each segment, never moving back."""
    times, positions = ToppraTimeParameterizer(v_max, a_max, mode=mode).compute(list(path))
    duration = times[-1]
    faster = ToppraTimeParameterizer(k * v_max, k**2 * a_max, mode=mode).compute(list(path))[0]
    assert abs(faster[-1] * k - duration) <= 1e-4 * duration
    looser = ToppraTimeParameterizer(1.5 * v_max, 1.3 * a_max, mode=mode).compute(list(path))[0]
    assert looser[-1] <= duration * (1 + 1e-6)
    if mode == "stop_at_waypoints":
        off_path, step_back = _on_segments(path, positions)
        assert off_path <= 1e-9 and step_back >= -1e-9
