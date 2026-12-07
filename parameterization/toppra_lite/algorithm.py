"""TOPP-RA for joint velocity and acceleration limits, in plain NumPy (see ``toppra_lite/__init__.py``)."""
import numpy as np

from .constraint import DiscretizationType, JointAccelerationConstraint, JointVelocityConstraint


def _u_bounds(dq, ddq, a_max):
    """Per joint, |dq·u + ddq·x| <= a gives u in [lo_j(x), hi_j(x)], each slope·x + offset.

    Returns the lower and upper bound lines, plus a cap on x from joints that don't move (dq ~ 0)."""
    lo, hi, x_cap = [], [], np.inf
    for d, dd, a in zip(dq, ddq, a_max):
        if abs(d) < 1e-12:
            if abs(dd) > 1e-12:
                x_cap = min(x_cap, a / abs(dd))
            continue
        slope = -dd / d
        if d > 0:
            lo.append((slope, -a / d))
            hi.append((slope, a / d))
        else:
            lo.append((slope, a / d))
            hi.append((slope, -a / d))
    return lo, hi, x_cap


def _max_x(constraints, x_upper):
    """Largest x in [0, x_upper] with c0·x + c1 <= 0 for every (c0, c1), or -1 if there is none."""
    low, high = 0.0, x_upper
    for c0, c1 in constraints:
        if c0 > 1e-15:
            high = min(high, -c1 / c0)
        elif c0 < -1e-15:
            low = max(low, -c1 / c0)
        elif c1 > 1e-12:
            return -1.0
    return high if high >= low - 1e-12 else -1.0


class _Trajectory:
    """q(t) with s(t) piecewise constant-acceleration between gridpoints (toppra's ParametrizeConstAccel)."""

    def __init__(self, path, ss, sd, u):
        self.path, self.ss, self.sd, self.u = path, ss, sd, u
        dt = 2 * np.diff(ss) / np.maximum(sd[:-1] + sd[1:], 1e-300)
        self.ts = np.r_[0.0, np.cumsum(dt)]
        self.duration = float(self.ts[-1])

    def __call__(self, t, order=0):
        scalar = np.ndim(t) == 0
        t = np.clip(np.atleast_1d(np.asarray(t, dtype=float)), 0.0, self.duration)
        i = np.clip(np.searchsorted(self.ts, t, side="right") - 1, 0, len(self.ts) - 2)
        tau = t - self.ts[i]
        s = np.minimum(self.ss[i] + self.sd[i] * tau + 0.5 * self.u[i] * tau**2, self.ss[-1])
        sd = self.sd[i] + self.u[i] * tau                     # ṡ(t)
        sdd = self.u[i]                                        # s̈(t)
        if order == 0:
            out = self.path(s)
        elif order == 1:                                       # q̇ = q'(s) ṡ
            out = self.path(s, 1) * sd[:, None]
        elif order == 2:                                       # q̈ = q''(s) ṡ² + q'(s) s̈
            out = self.path(s, 2) * (sd**2)[:, None] + self.path(s, 1) * sdd[:, None]
        else:
            raise ValueError("order must be 0, 1 or 2")
        return out[0] if scalar else out


class TOPPRA:
    """Same constructor and methods the course calls on ``toppra.algorithm.TOPPRA``."""

    def __init__(self, constraint_list, path, gridpoints=None, solver_wrapper=None, parametrizer=None):
        self.path = path
        velocity = next(c for c in constraint_list if isinstance(c, JointVelocityConstraint))
        acceleration = next(c for c in constraint_list if isinstance(c, JointAccelerationConstraint))
        self.v_max, self.a_max = velocity.limit, acceleration.limit
        self.interpolate = acceleration.discretization_scheme == DiscretizationType.Interpolation
        self.ss = np.asarray(gridpoints, dtype=float) if gridpoints is not None else propose_gridpoints(path)
        self._prepared = None

    def _prepare(self):
        """Per gridpoint: the u-bound lines and the maximum velocity curve (largest feasible x)."""
        if self._prepared is None:
            ss, n = self.ss, len(self.ss)
            dq = np.asarray(self.path(ss, 1), dtype=float).reshape(n, -1)
            ddq = np.asarray(self.path(ss, 2), dtype=float).reshape(n, -1)
            bounds, mvc = [], np.empty(n)
            for i in range(n):
                lo, hi, x_cap = _u_bounds(dq[i], ddq[i], self.a_max)
                if self.interpolate and i < n - 1:
                    # the limit must also hold at the next gridpoint, where x' = x + 2 ds u:
                    # |(dq' + 2 ds ddq') u + ddq' x| <= a has the same form
                    ds = ss[i + 1] - ss[i]
                    lo2, hi2, cap2 = _u_bounds(dq[i + 1] + 2 * ds * ddq[i + 1], ddq[i + 1], self.a_max)
                    lo, hi, x_cap = lo + lo2, hi + hi2, min(x_cap, cap2)
                with np.errstate(divide="ignore"):
                    x_vel = np.min(np.where(np.abs(dq[i]) > 1e-12, (self.v_max / np.abs(dq[i])) ** 2, np.inf))
                pairs = [(sl - sh, bl - bh) for sl, bl in lo for sh, bh in hi]      # lo_j(x) <= hi_k(x)
                mvc[i] = _max_x(pairs, min(x_vel, x_cap, 1e12))
                bounds.append((lo, hi))
            self._prepared = bounds, mvc
        return self._prepared

    def compute_controllable_sets(self, sd_start=0.0, sd_end=0.0):
        """Backward pass: the largest x at each gridpoint from which the end is still reachable. ``(N, 2)``."""
        bounds, mvc = self._prepare()
        ss, n = self.ss, len(self.ss)
        K = np.empty(n)
        K[-1] = min(sd_end**2, mvc[-1])
        for i in range(n - 2, -1, -1):
            ds = ss[i + 1] - ss[i]
            lo, _ = bounds[i]                                  # x + 2 ds lo_j(x) <= K[i+1] for every j
            K[i] = _max_x([(1 + 2 * ds * sl, 2 * ds * bl - K[i + 1]) for sl, bl in lo], mvc[i])
            if K[i] < 0:
                K[: i + 1] = -1.0
                break
        return np.column_stack([np.zeros(n), K])

    def compute_parameterization(self, sd_start=0.0, sd_end=0.0):
        """Forward pass: the greedy fastest x inside the controllable sets. Returns ``(sdd, sd, None)``."""
        bounds, _ = self._prepare()
        K = self.compute_controllable_sets(sd_start, sd_end)[:, 1]
        if K[0] < 0:
            return None, None, None
        ss, n = self.ss, len(self.ss)
        x, u = np.empty(n), np.zeros(n)
        x[0] = min(sd_start**2, K[0])
        for i in range(n - 1):
            ds = ss[i + 1] - ss[i]
            _, hi = bounds[i]
            u_max = min([sh * x[i] + bh for sh, bh in hi] + [np.inf])
            u[i] = min(u_max, (K[i + 1] - x[i]) / (2 * ds))
            x[i + 1] = min(max(x[i] + 2 * ds * u[i], 0.0), K[i + 1])   # stay inside the controllable set
            u[i] = (x[i + 1] - x[i]) / (2 * ds)
        return u[:-1], np.sqrt(x), None

    def compute_trajectory(self, sd_start=0.0, sd_end=0.0):
        sdd, sd, _ = self.compute_parameterization(sd_start, sd_end)
        if sd is None:
            return None
        return _Trajectory(self.path, self.ss, sd, np.r_[sdd, 0.0])


def propose_gridpoints(path, max_err_threshold=1e-4, max_iteration=100, max_seg_length=0.05, min_nb_points=100):
    """toppra's default grid: halve segments that are long or curved, then reach min_nb_points."""
    pts = [path.path_interval[0], path.path_interval[1]]
    for _ in range(max_iteration):
        added = False
        for a, b in zip(pts[:-1], pts[1:]):
            mid = 0.5 * (a + b)
            if b - a > max_seg_length or np.max(np.abs(0.5 * path(mid, 2) * (b - a) ** 2)) > max_err_threshold:
                pts.append(mid)
                added = True
        pts = sorted(pts)
        if not added:
            break
    while len(pts) < min_nb_points:
        pts = sorted(pts + [0.5 * (a + b) for a, b in zip(pts[:-1], pts[1:])])
    return np.array(pts)
