import sys
from typing import Callable, List, Optional, Tuple

import numpy as np


def _toppra():
    """Import TOPP-RA on first use rather than at the top: it also loads matplotlib (~0.3 s).

    In the browser (Pyodide, where ``sys.platform`` is "emscripten"), where the real ``toppra`` can't be installed,
    fall back to ``toppra_lite``, the course's small pure-NumPy teaching port of the same algorithm, and say so once
    per session, in one plain line. There it is how the course works, not something to fix, so it isn't a warning:
    a warning would point at this file and suggest a `pip install` the browser can't run.
    Anywhere else a missing or broken toppra is an error, never a silent switch to the port.
    """
    try:
        import toppra
        import toppra.algorithm
        import toppra.constraint
    except ImportError:
        if sys.platform != "emscripten":
            raise
        from parameterization import toppra_lite

        if not getattr(toppra_lite, "_announced", False):
            print(BROWSER_NOTE)
            toppra_lite._announced = True
        return toppra_lite
    return toppra


BROWSER_NOTE = ("Running in your browser: timing uses toppra-lite, the course's port of TOPP-RA "
                "(matches toppra to within 1e-5).")


MODES = ("smooth", "stop_at_waypoints")
GRID_STEP = 0.005  # radians of path between TOPP-RA gridpoints in "smooth" mode


class ToppraTimeParameterizer:
    """
    Time-optimal timing of a joint-space path with TOPP-RA, under per-joint
    velocity and acceleration limits.

    There are two ways to time a list of waypoints, selected with ``mode``:

    ``mode="smooth"`` (default)
        Treat the waypoints as samples of ONE continuous curve and time it in a
        single TOPP-RA solve. The robot keeps moving through the waypoints and
        only slows down where the path bends: joint acceleration is
        q''(s)·ṡ² + q'(s)·s̈, so a tightly curved stretch (large q'') forces a
        lower speed ṡ. Give it a smoothed path (``core.path_smoothing.smooth_path``)
        and the corners are wide curves the robot can take quickly.

        The curve is a cubic spline through the waypoints. Where it would stray
        more than ``max_deviation`` radians from the straight line between two
        waypoints (it swings wide around a sharp corner), the midpoint of that
        segment is added as an extra waypoint and the spline is refitted. This
        pins the curve to the geometry the collision checker validated: a smooth
        input is used as is, while a sharp corner becomes a tight curve that the
        robot takes slowly, as physics demands, but without being forced to stop
        at every waypoint.

    ``mode="stop_at_waypoints"`` (explicit safety fallback)
        Time each straight segment on its own, with a full stop at every waypoint.
        The robot follows the polyline exactly, with zero deviation, which is
        why it is the safe choice for a path whose corners must not be cut. It is
        slow: a 40-waypoint RRT path means 40 full stops, each costing a
        deceleration and an acceleration.

    TOPP-RA enforces the limits exactly at its gridpoints (every ``GRID_STEP`` radians of path in
    "smooth" mode), not between them. On a tight curve the acceleration can overshoot slightly in
    between: about 6 % at the demo's sharp corner, and 9.4 % observed on random paths with
    the default grid. The amount depends on the path and grid; these examples are not an upper
    bound. If a limit is hard, pass a lower ``a_max`` or use a finer grid (slower to solve).

    ``n_samples`` is how many (time, position) rows ``compute`` returns. It sets
    playback resolution, not the physics. In "smooth" mode the samples are
    evenly spaced in time. In "stop_at_waypoints" mode every waypoint is
    included, so the output can have more rows than ``n_samples``.

    ``compute(path, derivatives=True)`` also returns TOPP-RA's own joint velocities and
    accelerations at the same samples: what a controller's feedforward or a ROS
    ``JointTrajectory`` needs (``parameterization.trajectory_export`` writes them). They are
    exact derivatives of the timed curve. Differentiating the sampled positions instead, or
    fitting a new spline through them, adds its own error and can overshoot the limits.

    ``collision_check`` (opt-in): the curve "smooth" mode times is a spline fitted within
    ``max_deviation`` of the polyline, not the polyline itself, so it can clip an obstacle the
    polyline's collision check passed. Give a function that returns True for an invalid
    configuration, and every ``check_step`` radians of the fitted curve is checked first. If any
    sample is invalid, the path is timed in "stop_at_waypoints" mode instead: it follows the
    already-checked polyline exactly. (Not an error: the waypoints are fine, only the curve isn't,
    and this is what ``smooth_path`` does when its own curve fails.) ``used_fallback`` then says so.
    Without it (the default) nothing is checked and nothing changes.
    """

    def __init__(
        self,
        v_max: np.ndarray,
        a_max: np.ndarray,
        n_samples: int = 100,
        mode: str = "smooth",
        max_deviation: float = 0.01,
        collision_check: Optional[Callable[[np.ndarray], bool]] = None,
        check_step: float = 0.05,
    ):
        v_max, a_max = np.asarray(v_max, dtype=float), np.asarray(a_max, dtype=float)
        if v_max.ndim != 1 or v_max.size == 0 or v_max.shape != a_max.shape:
            raise ValueError("v_max and a_max must be nonempty vectors with the same shape")
        if not np.isfinite([v_max, a_max]).all() or np.any(v_max <= 0) or np.any(a_max <= 0):
            raise ValueError("All velocity and acceleration limits must be finite and > 0")
        if not isinstance(n_samples, (int, np.integer)) or n_samples < 2:
            raise ValueError("n_samples must be an integer >= 2")
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        if not np.isfinite(max_deviation) or max_deviation <= 0:
            raise ValueError("max_deviation must be finite and > 0")
        if not np.isfinite(check_step) or check_step <= 0:
            raise ValueError("check_step must be finite and > 0")
        self.v_max = v_max.copy()
        self.a_max = a_max.copy()
        self.n_samples = n_samples
        self.mode = mode
        self.max_deviation = float(max_deviation)
        self.collision_check = collision_check
        self.check_step = float(check_step)
        self.used_fallback = False   # True when the last compute() timed the polyline because the curve was invalid

    def compute(self, path: List[np.ndarray], derivatives: bool = False) -> Tuple[np.ndarray, ...]:
        """Return ``(time_stamps, positions)`` for a path from rest to rest.

        With ``derivatives=True``, return ``(time_stamps, positions, velocities, accelerations)``:
        each an array with one row per time stamp, velocities zero at both ends.
        """
        if len(path) < 2:
            raise ValueError("Path must contain at least two waypoints")

        waypoints = np.asarray(path, dtype=float)
        if waypoints.ndim != 2 or waypoints.shape[1] != len(self.v_max):
            raise ValueError("Path must have shape (N, dof) matching the limits")
        if not np.isfinite(waypoints).all():
            raise ValueError("Path must contain only finite values")
        if np.any(np.all(np.diff(waypoints, axis=0) == 0, axis=1)):
            raise ValueError("Path contains duplicate consecutive waypoints")

        self.used_fallback = False
        if self.mode == "smooth":
            return self._compute_smooth(waypoints, derivatives)
        return self._compute_stop_at_waypoints(waypoints, derivatives)

    # -- mode="smooth" -------------------------------------------------------

    def _compute_smooth(self, waypoints: np.ndarray, derivatives: bool) -> Tuple[np.ndarray, ...]:
        curve = _spline_near_polyline(waypoints, self.max_deviation)
        if self.collision_check is not None and not self._curve_is_clear(curve):
            self.used_fallback = True
            return self._compute_stop_at_waypoints(waypoints, derivatives)
        # TOPP-RA enforces the limits only at its gridpoints, so place them densely
        # enough (every GRID_STEP radians of path) to catch tight curves.
        length = curve.path_interval[1]
        gridpoints = np.linspace(0.0, length, int(np.ceil(length / GRID_STEP)) + 1)
        trajectory = self._solve(curve, gridpoints)

        times = np.linspace(0.0, trajectory.duration, self.n_samples)
        samples = _sample(trajectory, times, derivatives)
        _pin_ends(samples, waypoints[0], waypoints[-1])
        return (times, *samples)

    def _curve_is_clear(self, curve) -> bool:
        """Is every sample of the fitted curve, at most ``check_step`` radians of path apart, valid?"""
        length = curve.path_interval[1]
        samples = curve(np.linspace(0.0, length, int(np.ceil(length / self.check_step)) + 1))
        return not any(self.collision_check(q) for q in samples)

    # -- mode="stop_at_waypoints" --------------------------------------------

    def _compute_stop_at_waypoints(self, waypoints: np.ndarray, derivatives: bool) -> Tuple[np.ndarray, ...]:
        # A spline through exactly two points is a straight line, and each one is
        # timed from rest to rest, so the robot stops fully at every waypoint.
        ta = _toppra()
        segments = [self._solve(ta.SplineInterpolator([0, 1], pair))
                    for pair in zip(waypoints, waypoints[1:])]
        durations = np.array([segment.duration for segment in segments])
        if not np.isfinite(durations).all() or np.any(durations <= 0):
            raise RuntimeError("TOPP-RA returned a nonpositive or nonfinite segment duration")

        # Share the sample budget by segment duration, but give every segment at
        # least one interval so that every corner appears in the output.
        remaining = max(self.n_samples - len(waypoints), 0)
        quotas = remaining * durations / durations.sum()
        extra = np.floor(quotas).astype(int)
        order = np.argsort(-(quotas-extra), kind="stable")
        extra[order[:remaining-int(extra.sum())]] += 1
        intervals = 1 + extra

        time_parts, sample_parts = [], []
        offset = 0.0
        for i, (segment, duration, count) in enumerate(zip(segments, durations, intervals)):
            times = np.linspace(0, duration, int(count) + 1)
            samples = _sample(segment, times, derivatives)
            _pin_ends(samples, waypoints[i], waypoints[i+1])
            start = 0 if i == 0 else 1  # a segment's first sample is the previous one's last
            time_parts.append(offset + times[start:])
            sample_parts.append([values[start:] for values in samples])
            offset += duration
        return (np.concatenate(time_parts), *(np.vstack(parts) for parts in zip(*sample_parts)))

    # -- shared --------------------------------------------------------------

    def _solve(self, geometric_path, gridpoints=None):
        """One TOPP-RA solve from rest (ṡ = 0) to rest under the joint limits."""
        ta = _toppra()
        constraints = [
            ta.constraint.JointVelocityConstraint(self.v_max),
            ta.constraint.JointAccelerationConstraint(self.a_max),
        ]
        instance = ta.algorithm.TOPPRA(
            constraints, geometric_path, gridpoints=gridpoints, solver_wrapper="seidel",
            parametrizer="ParametrizeConstAccel",
        )
        trajectory = instance.compute_trajectory(0, 0)
        if trajectory is None:
            raise RuntimeError(
                "TOPP-RA found no feasible timing. "
                "Check the path and the velocity/acceleration limits."
            )
        return trajectory


def _sample(trajectory, times, derivatives):
    """Positions at ``times`` and, if ``derivatives``, velocities and accelerations too."""
    orders = (0, 1, 2) if derivatives else (0,)
    return [trajectory(times, order) for order in orders]


def _pin_ends(samples, start, end):
    """Put a rest-to-rest piece's first and last samples exactly on its waypoints, at rest."""
    samples[0][0], samples[0][-1] = start, end
    if len(samples) > 1:
        samples[1][[0, -1]] = 0.0


def _spline_near_polyline(waypoints: np.ndarray, max_deviation: float, max_rounds: int = 30):
    """Cubic spline through the waypoints, refined until it hugs the polyline.

    The spline is parameterized by arc length s, so ds is "radians travelled".
    Each round probes a few points inside every segment and splits the segments
    where the curve strays more than ``max_deviation`` from the straight chord.
    """
    ta = _toppra()
    probes = np.linspace(0, 1, 10)[1:-1]
    for _ in range(max_rounds):
        s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(waypoints, axis=0), axis=1))]
        curve = ta.SplineInterpolator(s, waypoints)
        too_far = []
        for i, (a, b) in enumerate(zip(waypoints, waypoints[1:])):
            on_curve = curve(s[i] + probes * (s[i+1] - s[i]))
            on_chord = a + probes[:, None] * (b - a)
            if np.linalg.norm(on_curve - on_chord, axis=1).max() > max_deviation:
                too_far.append(i)
        if not too_far:
            return curve
        midpoints = (waypoints[too_far] + waypoints[[i + 1 for i in too_far]]) / 2
        waypoints = np.insert(waypoints, [i + 1 for i in too_far], midpoints, axis=0)
    raise RuntimeError("Could not fit a curve within max_deviation of the path")
