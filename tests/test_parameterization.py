"""
Tests for time parameterization (parameterization/).

A motion planner produces a geometric path: an ordered list of joint
configurations with no timing information.  Time parameterization adds a
time dimension — computing how fast to move along the path while respecting
joint velocity and acceleration limits.

Two parameterizers are tested here:
  - ToppraTimeParameterizer  — time-optimal (TOPP-RA algorithm)
  - RuckigTimeParameterizer  — jerk-limited (Ruckig algorithm)

Both accept a path and limits; both return (time_stamps, trajectory).
"""

import numpy as np
import pytest

try:
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    TOPPRA_AVAILABLE = True
except ImportError:
    TOPPRA_AVAILABLE = False

try:
    from parameterization.ruckig_parameterization import RuckigTimeParameterizer
    RUCKIG_AVAILABLE = True
except ImportError:
    RUCKIG_AVAILABLE = False

skip_toppra = pytest.mark.skipif(not TOPPRA_AVAILABLE, reason="toppra not installed")
skip_ruckig = pytest.mark.skipif(not RUCKIG_AVAILABLE, reason="ruckig not installed")


# ---------------------------------------------------------------------------
# Shared test data
# ---------------------------------------------------------------------------

# A simple 3-waypoint path through 6D joint space
PATH = [
    np.zeros(6),
    np.array([0.3, -0.3, 0.2, -0.4, 0.1, 0.0]),
    np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0]),
]

V_MAX = np.ones(6) * 1.5   # rad/s per joint
A_MAX = np.ones(6) * 3.0   # rad/s² per joint
J_MAX = np.ones(6) * 10.0  # rad/s³ per joint (Ruckig only)


# ---------------------------------------------------------------------------
# TOPP-RA tests
# ---------------------------------------------------------------------------

@skip_toppra
def test_toppra_output_shape():
    """compute() must return (time_stamps, trajectory) with consistent shapes.

    time_stamps is 1-D with length n_samples; trajectory is 2-D with shape
    (n_samples, 6) — one row per time step, one column per joint.
    """
    n = 100
    tp = ToppraTimeParameterizer(V_MAX, A_MAX, n_samples=n)
    time_stamps, trajectory = tp.compute(PATH)

    assert time_stamps.ndim == 1, "time_stamps should be 1-D"
    assert time_stamps.shape[0] == n, f"Expected {n} time stamps, got {time_stamps.shape[0]}"
    assert trajectory.shape == (n, 6), f"Expected trajectory shape ({n}, 6), got {trajectory.shape}"


@skip_toppra
def test_toppra_duration_positive():
    """The trajectory duration must be strictly positive.

    A zero-duration trajectory would mean the robot teleports, which violates
    the velocity and acceleration constraints.
    """
    tp = ToppraTimeParameterizer(V_MAX, A_MAX, n_samples=100)
    time_stamps, _ = tp.compute(PATH)
    duration = time_stamps[-1] - time_stamps[0]
    assert duration > 0.0, f"Trajectory duration must be > 0, got {duration}"


@skip_toppra
def test_toppra_start_end_match():
    """The trajectory must begin at path[0] and end at path[-1].

    The parameterizer must not add or remove waypoints — it only adds timing.
    """
    tp = ToppraTimeParameterizer(V_MAX, A_MAX, n_samples=100)
    time_stamps, trajectory = tp.compute(PATH)

    assert np.allclose(trajectory[0], PATH[0], atol=1e-3), \
        "Trajectory start does not match path start"
    assert np.allclose(trajectory[-1], PATH[-1], atol=1e-3), \
        "Trajectory end does not match path end"


@skip_toppra
def test_toppra_n_samples():
    """Setting n_samples=50 must produce exactly 50 time stamps and trajectory rows.

    n_samples controls the temporal resolution of the output — it does not
    change the duration or the physics.
    """
    n = 50
    tp = ToppraTimeParameterizer(V_MAX, A_MAX, n_samples=n)
    time_stamps, trajectory = tp.compute(PATH)

    assert len(time_stamps) == n, f"Expected {n} samples, got {len(time_stamps)}"
    assert trajectory.shape[0] == n


@skip_toppra
def test_toppra_rejects_short_path():
    """A path with fewer than 2 waypoints must raise ValueError.

    A single waypoint is not a path — there is no segment to parameterize.
    """
    tp = ToppraTimeParameterizer(V_MAX, A_MAX)
    with pytest.raises(ValueError, match="at least two waypoints"):
        tp.compute([np.zeros(6)])


@skip_toppra
def test_toppra_rejects_duplicate_waypoints():
    """A path with two identical consecutive waypoints must raise ValueError.

    Duplicate waypoints create a zero-length segment that cannot be parameterized
    (it implies infinite velocity to advance the spline parameter).
    """
    tp = ToppraTimeParameterizer(V_MAX, A_MAX)
    duplicate_path = [np.zeros(6), np.zeros(6), np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])]
    with pytest.raises(ValueError, match="duplicate"):
        tp.compute(duplicate_path)


# ---------------------------------------------------------------------------
# Ruckig tests
# ---------------------------------------------------------------------------

@skip_ruckig
def test_ruckig_output_shape():
    """compute() must return a 2-D trajectory with one column per DOF.

    Ruckig parameterizes the path from first to last waypoint with jerk limits.
    The number of rows depends on the motion duration and dt, but columns must
    match the robot's DOF (6 for UR5).
    """
    rp = RuckigTimeParameterizer(V_MAX, A_MAX, J_MAX)
    time_stamps, trajectory = rp.compute(PATH)

    assert trajectory.ndim == 2, "trajectory must be 2-D"
    assert trajectory.shape[1] == 6, \
        f"trajectory must have 6 columns (one per joint), got {trajectory.shape[1]}"
    assert len(time_stamps) == trajectory.shape[0], \
        "time_stamps length must match trajectory row count"


@skip_ruckig
def test_ruckig_duration_positive():
    """The Ruckig trajectory must have a strictly positive duration.

    A motion from q_start to q_goal (different configurations) always takes
    nonzero time under finite velocity and acceleration limits.
    """
    rp = RuckigTimeParameterizer(V_MAX, A_MAX, J_MAX)
    time_stamps, _ = rp.compute(PATH)
    duration = time_stamps[-1] - time_stamps[0]
    assert duration > 0.0, f"Ruckig trajectory duration must be > 0, got {duration}"


# ---------------------------------------------------------------------------
# API contract tests — prevent regression on constructor kwargs and return type
# ---------------------------------------------------------------------------

def test_constructor_kwargs():
    """ToppraTimeParameterizer takes v_max and a_max, not velocity_limits/acceleration_limits."""
    import inspect

    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    sig = inspect.signature(ToppraTimeParameterizer.__init__)
    params = list(sig.parameters.keys())
    assert 'v_max' in params, f"Expected v_max param, got: {params}"
    assert 'a_max' in params, f"Expected a_max param, got: {params}"
    assert 'velocity_limits' not in params, "velocity_limits param was renamed to v_max"
    assert 'acceleration_limits' not in params, "acceleration_limits param was renamed to a_max"


@skip_toppra
def test_compute_returns_tuple_of_timestamps_then_trajectory():
    """compute() must return (time_stamps, trajectory) — time_stamps first."""
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    v = np.ones(6) * 2.0
    a = np.ones(6) * 1.5
    param = ToppraTimeParameterizer(v_max=v, a_max=a)
    path = [np.zeros(6), np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])]
    result = param.compute(path)
    assert isinstance(result, tuple) and len(result) == 2, "compute() must return a 2-tuple"
    time_stamps, trajectory = result
    assert time_stamps[0] == pytest.approx(0.0), "time_stamps must start at 0"
    assert time_stamps[-1] > 0, "time_stamps must end > 0"
    assert trajectory.shape[1] == 6, "trajectory must have 6 joints"
    assert time_stamps.ndim == 1, "first return value must be time_stamps (1D)"
    assert trajectory.ndim == 2, "second return value must be trajectory (2D)"


@skip_toppra
def test_toppra_preserves_joint_limits_and_every_polyline_corner():
    from core.robot_model import UR5RobotModel

    lo, hi = UR5RobotModel().joint_limits()
    path = np.zeros((4, 6))
    path[:, 0] = [2.5, 2.5, hi[0], hi[0]]
    path[:, 1] = [0., 1., 1., 0.]
    t, q = ToppraTimeParameterizer(np.ones(6), np.ones(6), n_samples=200,
                                   mode="stop_at_waypoints").compute(path)
    assert np.all(q >= lo-1e-9) and np.all(q <= hi+1e-9)
    assert np.all(np.diff(t) > 0)
    for corner in path:
        assert np.any(np.all(q == corner, axis=1))
    # The straight line between returned samples must not skip a corner.
    moving = np.count_nonzero(np.abs(np.diff(q, axis=0)) > 1e-12, axis=1)
    assert np.all(moving <= 1)


@skip_toppra
def test_toppra_preserves_corners_even_when_sample_budget_is_small():
    path = np.array([[0., 0.], [0., 1.], [1., 1.], [1., 0.]])
    t, q = ToppraTimeParameterizer(np.ones(2), np.ones(2), n_samples=2,
                                   mode="stop_at_waypoints").compute(path)
    assert len(t) == len(path)
    np.testing.assert_array_equal(q, path)


@skip_toppra
def test_toppra_segment_timing_respects_velocity_and_acceleration_limits():
    path = np.array([[0., 0.], [.3, -.7], [.1, .2]])
    v, a = np.array([.5, 1.]), np.array([.8, 1.2])
    t, q = ToppraTimeParameterizer(v, a, n_samples=2000, mode="stop_at_waypoints").compute(path)
    dt = np.diff(t)
    velocity = np.diff(q, axis=0) / dt[:, None]
    acceleration = np.diff(velocity, axis=0) / ((dt[:-1]+dt[1:])/2)[:, None]
    assert np.all(np.abs(velocity) <= v*1.01)
    assert np.all(np.abs(acceleration) <= a*1.01)


# ---------------------------------------------------------------------------
# TOPP-RA modes: one smooth curve (default) vs. a full stop at every waypoint
# ---------------------------------------------------------------------------

# A quarter circle sampled at 40 waypoints: geometrically smooth, but a polyline.
ARC = np.column_stack([np.cos(np.linspace(0, np.pi/2, 40)), np.sin(np.linspace(0, np.pi/2, 40))])


def _speeds(t, q):
    return np.linalg.norm(np.diff(q, axis=0), axis=1) / np.diff(t)


def _distance_to_polyline(q, polyline):
    best = np.inf
    for a, b in zip(polyline, polyline[1:]):
        u = np.clip(np.dot(q - a, b - a) / np.dot(b - a, b - a), 0, 1)
        best = min(best, np.linalg.norm(q - (a + u*(b - a))))
    return best


@skip_toppra
def test_toppra_default_keeps_moving_through_waypoints():
    """Regression for #43: the default must not stop at each of the 40 waypoints."""
    t, q = ToppraTimeParameterizer(np.ones(2), np.ones(2), n_samples=400).compute(ARC)
    t_stop, _ = ToppraTimeParameterizer(np.ones(2), np.ones(2), n_samples=400,
                                        mode="stop_at_waypoints").compute(ARC)
    speeds = _speeds(t, q)
    interior = speeds[len(speeds)//4: -len(speeds)//4]  # skip the start/stop ramps
    assert interior.min() > 0.5, "the robot should cruise through the waypoints"
    assert t[-1] < 0.3 * t_stop[-1], "40 full stops must cost far more time than none"


@skip_toppra
def test_toppra_smooth_mode_respects_velocity_and_acceleration_limits():
    v, a = np.array([.5, 1.]), np.array([.8, 1.2])
    t, q = ToppraTimeParameterizer(v, a, n_samples=2000).compute(ARC)
    dt = np.diff(t)
    velocity = np.diff(q, axis=0) / dt[:, None]
    acceleration = np.diff(velocity, axis=0) / ((dt[:-1]+dt[1:])/2)[:, None]
    assert np.all(np.abs(velocity) <= v*1.02)
    assert np.all(np.abs(acceleration) <= a*1.05)


@skip_toppra
def test_toppra_smooth_mode_stays_on_a_sharp_polyline():
    """Refinement pins the curve: a sharp corner is rounded by only ~max_deviation."""
    corner = np.array([[0., 0.], [1., 0.], [1., 1.]])
    tp = ToppraTimeParameterizer(np.ones(2), np.ones(2), n_samples=2000)
    _, q = tp.compute(corner)
    worst = max(_distance_to_polyline(p, corner) for p in q)
    assert worst < 1.5 * tp.max_deviation
    assert np.all(q >= corner.min(axis=0) - 1.5*tp.max_deviation)
    assert np.all(q <= corner.max(axis=0) + 1.5*tp.max_deviation)


@skip_toppra
def test_toppra_rejects_unknown_mode():
    with pytest.raises(ValueError, match="mode"):
        ToppraTimeParameterizer(V_MAX, A_MAX, mode="fast")


@skip_toppra
def test_default_pipeline_smooth_path_then_toppra():
    """#43 pipeline: shortcut -> checked smooth curve -> one TOPP-RA solve."""
    from core.path_smoothing import smooth_path

    zigzag = np.array([[0., 0.], [.5, .4], [1., -.1], [1.5, .5], [2., 0.]])
    lower, upper = np.array([-.2, -.3]), np.array([2.1, .6])
    curve = smooth_path(zigzag, collision_check=lambda q: False, shortcut_iterations=0,
                        joint_limits=(lower, upper))
    t, q = ToppraTimeParameterizer(np.ones(2), np.ones(2), n_samples=500).compute(curve)
    # The #43 bug: timing these 100 curve samples with a stop at each one took ~10x longer.
    t_stop, _ = ToppraTimeParameterizer(np.ones(2), np.ones(2),
                                        mode="stop_at_waypoints").compute(curve)
    assert np.all(q >= lower) and np.all(q <= upper)
    speeds = _speeds(t, q)
    assert speeds[len(speeds)//10: -len(speeds)//10].min() > 0.1, "no full stop mid-path"
    assert t[-1] < 0.25 * t_stop[-1]


@skip_ruckig
@pytest.mark.parametrize('path', [
    np.array([[0., 0.], [0., 1.], [1., 1.]]),
    np.array([[0., 0.], [.2, 1.], [.9, .7]]),
])
def test_ruckig_retains_corners_and_stays_on_each_joint_space_segment(path):
    r = RuckigTimeParameterizer(np.array([.4, 1.]), np.ones(2), np.ones(2))
    t, q = r.compute(path)
    assert np.all(np.diff(t) > 0)
    for waypoint in path:
        assert np.any(np.all(q == waypoint, axis=1))
    indices = [np.flatnonzero(np.all(q == waypoint, axis=1))[0] for waypoint in path]
    for a, b, begin, end in zip(path, path[1:], indices, indices[1:]):
        delta = b-a
        section = q[begin:end+1]
        progress = ((section-a) @ delta) / np.dot(delta, delta)
        assert np.all((progress >= -1e-12) & (progress <= 1+1e-12))
        np.testing.assert_allclose(section, a+progress[:, None]*delta, atol=1e-12)


@skip_ruckig
def test_ruckig_detour_avoids_the_obstacle_on_the_direct_move():
    path = np.array([[0., 0.], [0., 1.], [1., 1.]])
    r = RuckigTimeParameterizer(np.ones(2), np.ones(2), np.ones(2))
    _, q = r.compute(path)
    assert np.all(np.linalg.norm(q-[.5, .5], axis=1) >= .1)


@skip_ruckig
@pytest.mark.parametrize('dt', [.01, 1., 10.])
def test_ruckig_includes_exact_endpoint_and_continuous_duration(dt):
    r = RuckigTimeParameterizer(np.ones(1), np.ones(1), np.ones(1))
    t, q = r.compute([[0.], [1.]], dt=dt)
    assert len(t) >= 2
    np.testing.assert_array_equal(q[0], [0.])
    np.testing.assert_array_equal(q[-1], [1.])
    # Rest-to-rest unit displacement with unit jerk: duration = 4*cuberoot(1/2).
    assert t[-1] == pytest.approx(4*np.cbrt(.5))
    assert np.all(np.diff(t) > 0)


@skip_ruckig
def test_ruckig_closed_path_and_duplicate_waypoints():
    r = RuckigTimeParameterizer(np.ones(1), np.ones(1), np.ones(1))
    t, q = r.compute([[0.], [0.], [1.], [0.]])
    assert np.any(q[:, 0] == 1.)
    np.testing.assert_array_equal(q[[0, -1]], [[0.], [0.]])
    assert np.all(np.diff(t) > 0)


@skip_ruckig
def test_ruckig_stationary_path_has_one_sample():
    r = RuckigTimeParameterizer(np.ones(1), np.ones(1), np.ones(1))
    t, q = r.compute([[.3], [.3], [.3]])
    np.testing.assert_array_equal(t, [0.])
    np.testing.assert_array_equal(q, [[.3]])


@skip_ruckig
@pytest.mark.parametrize('dt', [0, -.1, np.nan, np.inf, -np.inf])
def test_ruckig_rejects_invalid_dt(dt):
    # Before #17 a bad dt could spin the Ruckig update loop forever. The loop is gone,
    # so this runs in-process; pytest-timeout (pyproject.toml) still bounds any regression.
    r = RuckigTimeParameterizer(np.ones(1), np.ones(1), np.ones(1))
    with pytest.raises(ValueError, match='dt'):
        r.compute([[0.], [1.]], dt=dt)


@skip_ruckig
@pytest.mark.parametrize('index', [0, 1, 2])
@pytest.mark.parametrize('value', [0., -1., np.nan, np.inf])
def test_ruckig_rejects_invalid_motion_limits(index, value):
    limits = [np.ones(1), np.ones(1), np.ones(1)]
    limits[index][0] = value
    with pytest.raises(ValueError, match='finite and > 0'):
        RuckigTimeParameterizer(*limits)


@skip_ruckig
@pytest.mark.parametrize('path', [[], [0.], [[0., 1.]], [[np.nan]], [[np.inf]]])
def test_ruckig_rejects_empty_malformed_or_nonfinite_paths(path):
    r = RuckigTimeParameterizer(np.ones(1), np.ones(1), np.ones(1))
    with pytest.raises(ValueError, match='Path'):
        r.compute(path)


@skip_ruckig
def test_ruckig_segment_timing_respects_all_joint_derivative_limits():
    path = [[0., 0.], [.1, -.4], [-.2, .3]]
    limits = [np.array([.5, .8]), np.array([.7, 1.1]), np.array([1.4, 2.1])]
    t, q = RuckigTimeParameterizer(*limits).compute(path, dt=.005)
    divided_difference = q
    # Divided differences use the actual nonuniform timestamps at corners.
    # Multiplying by order! bounds each derivative of the continuous motion.
    for order, factor, limit in zip([1, 2, 3], [1, 2, 6], limits):
        divided_difference = np.diff(divided_difference, axis=0) / (t[order:]-t[:-order])[:, None]
        assert np.all(np.abs(factor*divided_difference) <= limit*1.001)


@skip_toppra
def test_doc06_timing_example_prints_what_the_doc_says():
    """docs/06 section 12 quotes durations; run its snippet and compare."""
    import contextlib
    import io
    import re
    from pathlib import Path

    doc = (Path(__file__).resolve().parents[1] / "docs" / "08_toppra.md").read_text()
    section = doc.split("## 12. In This Repo")[1]
    code = re.search(r"```python\n(.*?)```", section, re.S).group(1)
    expected = re.search(r"```text\n(.*?)```", section, re.S).group(1)

    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        exec(code, {})
    for doc_line, run_line in zip(expected.splitlines(), out.getvalue().splitlines(), strict=True):
        assert doc_line.split()[0] == run_line.split()[0]
        assert float(run_line.split()[1]) == pytest.approx(float(doc_line.split()[1]), rel=0.02)


# --- the opt-in check of the curve smooth mode times ------------------------------------------------------------------
_CORNER = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])


def _distances_to_polyline(points, polyline):
    """Each point's distance to the nearest segment of the polyline."""
    best = np.full(len(points), np.inf)
    for a, b in zip(polyline, polyline[1:]):
        u = np.clip(((points - a) @ (b - a)) / ((b - a) @ (b - a)), 0.0, 1.0)
        best = np.minimum(best, np.linalg.norm(points - (a + u[:, None] * (b - a)), axis=1))
    return best


def _disc_on_the_curve_off_the_polyline():
    """A disc where the fitted curve cuts the corner, clear of the polyline: the curve hits it, the path doesn't."""
    from parameterization import toppra_parameterization as tp

    curve = tp._spline_near_polyline(_CORNER, 0.01)
    on_curve = curve(np.linspace(0.0, curve.path_interval[1], 2001))
    off = _distances_to_polyline(on_curve, _CORNER)
    i = int(np.argmax(off))
    center, radius = on_curve[i], off[i] / 2
    return (lambda q: bool(np.linalg.norm(np.asarray(q) - center) < radius)), radius


def test_a_curve_that_clips_falls_back_to_the_checked_polyline():
    hits, radius = _disc_on_the_curve_off_the_polyline()
    assert radius > 1e-3 and not any(hits(q) for q in np.linspace(_CORNER[0], _CORNER[1], 400)) \
        and not any(hits(q) for q in np.linspace(_CORNER[1], _CORNER[2], 400))      # the path itself is clear
    # The disc is ~0.004 rad across (the curve stays within 0.01 rad of the path), so check finely enough to see it.
    checked = ToppraTimeParameterizer(np.ones(2), np.ones(2), collision_check=hits, check_step=0.001)
    t, q = checked.compute(_CORNER)
    assert checked.used_fallback
    t_stop, q_stop = ToppraTimeParameterizer(np.ones(2), np.ones(2), mode="stop_at_waypoints").compute(_CORNER)
    np.testing.assert_array_equal(t, t_stop)
    np.testing.assert_array_equal(q, q_stop)
    assert not any(hits(x) for x in q)


def test_a_clear_curve_is_timed_exactly_as_without_the_check():
    plain_t, plain_q = ToppraTimeParameterizer(np.ones(2), np.ones(2)).compute(_CORNER)
    checked = ToppraTimeParameterizer(np.ones(2), np.ones(2), collision_check=lambda q: False)
    t, q = checked.compute(_CORNER)
    assert not checked.used_fallback
    assert t.tobytes() == plain_t.tobytes() and q.tobytes() == plain_q.tobytes()


def test_check_step_must_be_positive():
    with pytest.raises(ValueError, match="check_step"):
        ToppraTimeParameterizer(np.ones(2), np.ones(2), check_step=0.0)
