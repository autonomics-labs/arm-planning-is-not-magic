from typing import List, Tuple

import numpy as np

try:
    import toppra as ta
    import toppra.algorithm as algo
    import toppra.constraint as constraint
except ImportError as e:
    raise ImportError(
        "TOPP-RA is required. Install via: pip install toppra"
    ) from e


class ToppraTimeParameterizer:
    """
    TOPP-RA based time parameterizer with robust solver fallback.

    TOPP-RA (Time-Optimal Path Parameterization via Reachability Analysis)
    times each straight segment of the supplied joint-space polyline while
    respecting joint velocity and acceleration constraints. The robot stops
    at every waypoint, so corners are preserved without spline overshoot.
    This is time-optimal per segment, not a globally blended trajectory.

    The ``n_samples`` parameter controls how many time steps are used when
    sampling the continuous trajectory back into a discrete array. A higher
    value produces a smoother visualization and finer playback, but does **not**
    change the underlying physics. Samples include every waypoint and are
    distributed approximately by segment duration; timestamps need not be
    uniform. If n_samples is smaller than the waypoint count, the output grows
    to include every corner. Full stops trade execution time for preserving
    the geometry validated by the planner.
    """

    def __init__(self, v_max: np.ndarray, a_max: np.ndarray, n_samples: int = 100):
        v_max, a_max = np.asarray(v_max, dtype=float), np.asarray(a_max, dtype=float)
        if v_max.ndim != 1 or v_max.size == 0 or v_max.shape != a_max.shape:
            raise ValueError("v_max and a_max must be nonempty vectors with the same shape")
        if not np.isfinite([v_max, a_max]).all() or np.any(v_max <= 0) or np.any(a_max <= 0):
            raise ValueError("All velocity and acceleration limits must be finite and > 0")
        if not isinstance(n_samples, (int, np.integer)) or n_samples < 2:
            raise ValueError("n_samples must be an integer >= 2")
        self.v_max = v_max.copy()
        self.a_max = a_max.copy()
        self.n_samples = n_samples

    def compute(self, path: List[np.ndarray]) -> Tuple[np.ndarray, np.ndarray]:
        """Time a finite, nondegenerate polyline, retaining its exact corners."""
        if len(path) < 2:
            raise ValueError("Path must contain at least two waypoints")

        waypoints = np.asarray(path, dtype=float)
        if waypoints.ndim != 2 or waypoints.shape[1] != len(self.v_max):
            raise ValueError("Path must have shape (N, dof) matching the limits")
        if not np.isfinite(waypoints).all():
            raise ValueError("Path must contain only finite values")
        if np.any(np.all(np.diff(waypoints, axis=0) == 0, axis=1)):
            raise ValueError("Path contains duplicate consecutive waypoints")

        segments = [self._compute_segment(pair) for pair in zip(waypoints, waypoints[1:])]
        durations = np.array([segment.duration for segment in segments])
        if not np.isfinite(durations).all() or np.any(durations <= 0):
            raise RuntimeError("TOPP-RA returned a nonpositive or nonfinite segment duration")

        # Allocate at least one interval per segment, retaining every corner
        # even if the caller requested fewer samples than input waypoints.
        remaining = max(self.n_samples - len(waypoints), 0)
        quotas = remaining * durations / durations.sum()
        extra = np.floor(quotas).astype(int)
        order = np.argsort(-(quotas-extra), kind="stable")
        extra[order[:remaining-int(extra.sum())]] += 1
        intervals = 1 + extra

        time_parts, position_parts = [], []
        offset = 0.0
        for i, (segment, duration, count) in enumerate(zip(segments, durations, intervals)):
            times = np.linspace(0, duration, int(count) + 1)
            positions = segment(times)
            positions[0], positions[-1] = waypoints[i], waypoints[i+1]
            start = 0 if i == 0 else 1
            time_parts.append(offset + times[start:])
            position_parts.append(positions[start:])
            offset += duration
        return np.concatenate(time_parts), np.vstack(position_parts)

    def _compute_segment(self, endpoints):
        # With exactly two waypoints this interpolator is a straight line.
        # Solving segments separately permits a full stop at each sharp corner.
        path_spline = ta.SplineInterpolator(
            [0, 1],
            np.asarray(endpoints),
        )

        # Constraints
        v_constraint = constraint.JointVelocityConstraint(self.v_max)
        a_constraint = constraint.JointAccelerationConstraint(self.a_max)

        # Try seidel first, fallback to qpoases
        for solver in ["seidel", "qpoases"]:
            try:
                instance = algo.TOPPRA(
                    [v_constraint, a_constraint], path_spline, solver_wrapper=solver,
                    parametrizer="ParametrizeConstAccel",
                )
                result = instance.compute_trajectory(0, 0)
                if result is not None:
                    break
            except Exception as e:
                print(f"TOPP-RA solver {solver} failed: {e}")
                result = None

        if result is None:
            raise RuntimeError(
                "TOPP-RA failed to compute trajectory. "
                "Check your path and velocity/acceleration limits."
            )

        return result
