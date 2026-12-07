"""
Ruckig time parameterizer.

This module uses offline Ruckig calculations to time a joint-space polyline
without changing its geometry. Motion stops at each waypoint.

Install Ruckig first:
    pip install ruckig
"""

import numpy as np

try:
    import ruckig
except ImportError as e:
    raise ImportError(
        "Ruckig Python bindings are required. Install via:\n"
        "    pip install ruckig"
    ) from e


class RuckigTimeParameterizer:
    """
    Ruckig-based time parameterizer with full stops at every waypoint.

    Each segment uses a one-dimensional progress trajectory shared by every
    joint. Its limits are the tightest scaled joint limits, so q(t) remains
    on the supplied straight segment while velocity, acceleration and jerk
    remain bounded. Full stops preserve corners without blending or detours.
    Every waypoint and the exact final time are sampled, even when a segment
    takes less than dt. Consecutive duplicate waypoints are ignored.

    Accepts:
      - path: list of joint configurations [q0, ..., qN]
      - velocity limits (rad/s)
      - acceleration limits (rad/s^2)
      - jerk limits (rad/s^3)

    Produces:
      - time stamps
      - trajectory array [t, q(t)]
    """

    def __init__(self, v_max: np.ndarray, a_max: np.ndarray, j_max: np.ndarray):
        v_max, a_max, j_max = (np.asarray(x, dtype=float) for x in (v_max, a_max, j_max))
        if v_max.ndim != 1 or not v_max.size or not v_max.shape == a_max.shape == j_max.shape:
            raise ValueError("Velocity, acceleration and jerk limits must be matching nonempty vectors")
        if not np.isfinite([v_max, a_max, j_max]).all() or np.any(np.array([v_max, a_max, j_max]) <= 0):
            raise ValueError("All velocity, acceleration and jerk limits must be finite and > 0")
        self.v_max = v_max.copy()
        self.a_max = a_max.copy()
        self.j_max = j_max.copy()
        self.dof = v_max.shape[0]

    def compute(self, path, dt=0.01, derivatives=False):
        """
        Time a polyline with zero velocity and acceleration at every waypoint.

        Args:
            path: finite array of shape (N, dof), N >= 1
            dt: finite, positive sample interval in seconds; waypoint times
                may create shorter intervals
            derivatives: also return Ruckig's own joint velocities and accelerations

        Returns:
            time_stamps: strictly increasing times (one zero for a stationary path)
            trajectory: numpy array (len(time_stamps), dof)
            velocities, accelerations: arrays of the same shape, only if ``derivatives``
        """
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and > 0")
        waypoints = np.asarray(path, dtype=float)
        if waypoints.ndim != 2 or not len(waypoints) or waypoints.shape[1] != self.dof:
            raise ValueError("Path must be a nonempty array with shape (N, dof) matching the limits")
        if not np.isfinite(waypoints).all():
            raise ValueError("Path must contain only finite values")

        time_parts = [np.array([0.])]
        position_parts = [waypoints[:1].copy()]
        rate_parts = [np.zeros((1, 2))]  # progress velocity and acceleration: at rest
        delta_parts = [np.zeros((1, self.dof))]
        offset = 0.0
        for start, end in zip(waypoints, waypoints[1:]):
            delta = end-start
            moving = delta != 0
            if not moving.any():
                continue
            # Every joint moves along the same straight segment, so one 1-DOF Ruckig problem
            # (the progress along the segment) times them all: sample it, then map it back.
            duration, times, progress, rates = self._segment_samples(delta, moving, dt, derivatives)
            if offset + duration == offset:
                # Far too short for the clock to advance (a ~1e-40 rad move after seconds of
                # motion): land the previous sample on this waypoint instead.
                position_parts[-1][-1] = end
                continue

            positions = start + progress[:, None]*delta
            positions[-1] = end
            time_parts.append(offset + times)
            position_parts.append(positions)
            if derivatives:
                rate_parts.append(rates)
                delta_parts.append(np.broadcast_to(delta, positions.shape))
            offset += duration

        time_stamps = np.concatenate(time_parts)
        if np.any(np.diff(time_stamps) <= 0):
            raise ValueError("dt is too small to represent increasing trajectory timestamps")
        if not derivatives:
            return time_stamps, np.vstack(position_parts)
        # The joints move together along each segment, so a joint's velocity and acceleration are
        # the progress rates (fractions of the segment per second, per second^2) times its own move.
        rates, deltas = np.vstack(rate_parts), np.vstack(delta_parts)
        return time_stamps, np.vstack(position_parts), rates[:, :1] * deltas, rates[:, 1:] * deltas

    def _segment_samples(self, delta, moving, dt, derivatives=False):
        """Time one straight segment from rest to rest.

        Returns (duration, times, progress, rates): sample times within the segment, ending at
        `duration`, the fraction of the segment covered at each one (ending at 1), and that
        fraction's first and second time derivatives (one row per time, two columns; None
        unless ``derivatives``: reading them from Ruckig doubles the sampling cost).

        Progress is measured in radians, from 0 to the largest joint move, so joint i is at
        start + (p / span) * delta. That keeps Ruckig's limits at their real size even for a
        1e-12 rad move; a 0..1 progress would need limits of 1e12, which Ruckig rejects.
        Each joint's limit is scaled by span / |delta_i|, and the tightest one wins.
        """
        scale = np.abs(delta[moving])
        span = float(scale.max())
        otg = ruckig.Ruckig(1, dt)
        inp = ruckig.InputParameter(1)
        inp.current_position = [0.]
        inp.current_velocity = inp.current_acceleration = [0.]
        inp.target_position = [span]
        inp.target_velocity = inp.target_acceleration = [0.]
        # A joint that barely moves never limits the segment: its ratio may even overflow
        # to inf (a 1e-310 rad move), which min() then rightly ignores.
        with np.errstate(over="ignore"):
            ratio = span / scale
            inp.max_velocity = [float(np.min(self.v_max[moving] * ratio))]
            inp.max_acceleration = [float(np.min(self.a_max[moving] * ratio))]
            inp.max_jerk = [float(np.min(self.j_max[moving] * ratio))]
        otg.validate_input(inp)

        segment = ruckig.Trajectory(1)
        result = otg.calculate(inp, segment)
        if result not in (ruckig.Result.Working, ruckig.Result.Finished):
            raise RuntimeError(f"Ruckig failed to compute a segment: {result}")
        duration = segment.duration
        if duration == 0:
            # A move below Ruckig's precision (about 1e-16 rad) counts as already done.
            # It still takes time: from rest to rest over a tiny distance only the jerk
            # limit binds, and the fastest such motion lasts (32 * distance / jerk)^(1/3).
            duration = (32.0 * span / inp.max_jerk[0]) ** (1.0 / 3.0)
            if not duration > 0:  # it underflows for absurd limits, e.g. a 1e-300 rad move at a jerk of 1e300
                raise RuntimeError("Ruckig returned a nonpositive or nonfinite segment duration")
            return duration, np.array([duration]), np.array([1.0]), np.zeros((1, 2))
        if not np.isfinite(duration) or duration < 0:
            raise RuntimeError("Ruckig returned a nonpositive or nonfinite segment duration")
        # Offline sampling is bounded by the calculated duration; it cannot hang on a
        # nonadvancing online update. Always include the endpoint, and drop an arange
        # sample that rounding put within a hair of it (no near-zero time steps).
        times = np.arange(dt, duration, dt)
        times = np.r_[times[times < duration - 1e-6 * dt], duration]
        if not derivatives:
            progress = np.array([segment.at_time(float(t))[0][0] for t in times]) / span
            return duration, times, progress, None
        # at_time gives (position, velocity, acceleration) of the 1-DOF progress, in radians
        states = np.array([[value[0] for value in segment.at_time(float(t))] for t in times]) / span
        return duration, times, states[:, 0], states[:, 1:]
