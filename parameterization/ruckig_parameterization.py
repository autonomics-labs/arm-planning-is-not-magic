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

    def compute(self, path, dt=0.01):
        """
        Time a polyline with zero velocity and acceleration at every waypoint.

        Args:
            path: finite array of shape (N, dof), N >= 1
            dt: finite, positive sample interval in seconds; waypoint times
                may create shorter intervals

        Returns:
            time_stamps: strictly increasing times (one zero for a stationary path)
            trajectory: numpy array (len(time_stamps), dof)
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
        offset = 0.0
        for start, end in zip(waypoints, waypoints[1:]):
            delta = end-start
            moving = delta != 0
            if not moving.any():
                continue
            scale = np.abs(delta[moving])
            otg = ruckig.Ruckig(1, dt)
            inp = ruckig.InputParameter(1)
            inp.current_position = [0.]
            inp.current_velocity = inp.current_acceleration = [0.]
            inp.target_position = [1.]
            inp.target_velocity = inp.target_acceleration = [0.]
            inp.max_velocity = [float(np.min(self.v_max[moving] / scale))]
            inp.max_acceleration = [float(np.min(self.a_max[moving] / scale))]
            inp.max_jerk = [float(np.min(self.j_max[moving] / scale))]
            otg.validate_input(inp)

            segment = ruckig.Trajectory(1)
            result = otg.calculate(inp, segment)
            if result not in (ruckig.Result.Working, ruckig.Result.Finished):
                raise RuntimeError(f"Ruckig failed to compute a segment: {result}")
            duration = segment.duration
            if not np.isfinite(duration) or duration <= 0:
                raise RuntimeError("Ruckig returned a nonpositive or nonfinite segment duration")

            # Offline sampling is bounded by the calculated duration; it cannot
            # hang on a nonadvancing online update. Always include the endpoint.
            times = np.r_[np.arange(dt, duration, dt), duration]
            progress = np.array([segment.at_time(float(t))[0][0] for t in times])
            positions = start + progress[:, None]*delta
            positions[-1] = end
            time_parts.append(offset + times)
            position_parts.append(positions)
            offset += duration

        time_stamps = np.concatenate(time_parts)
        if np.any(np.diff(time_stamps) <= 0):
            raise ValueError("dt is too small to represent increasing trajectory timestamps")
        return time_stamps, np.vstack(position_parts)
