"""Path smoothing utilities for robot motion planning.

This module provides functions to smooth jagged paths from sampling-based
planners (RRT, PRM, etc.) to produce smoother, more natural robot motions.

The default pipeline (see ``smooth_path``) is:
    shortcut the zig-zag -> fit a smooth curve -> check that curve against
    collisions and joint limits -> fall back to the polyline if it fails.
Feed the result to ``ToppraTimeParameterizer`` and the robot sweeps through
wide, rounded corners instead of stopping at each waypoint.
"""

from typing import Callable, List, Optional, Tuple, Union

import numpy as np

from core.robot_model import euclidean_distance

# What a randomized step takes as `rng`. Two ways, both supported:
# - None, the default: NumPy's global random state, as always, so ``np.random.seed(n)`` before the call repeats it.
# - A generator of its own: a NumPy Generator (``np.random.default_rng(n)``) or just an int seed. Nothing else in the
#   program can shift it, which makes it the cleaner choice for new code. A legacy ``np.random.RandomState(n)`` is
#   accepted too, and makes the same picks ``np.random.seed(n)`` does.
RNG = Union[np.random.Generator, np.random.RandomState, int, None]


def make_rng(rng: RNG = None):
    """The generator `rng` stands for: None is NumPy's global random state (the ``np.random`` module, which
    ``np.random.seed`` controls); an int becomes ``np.random.default_rng(rng)``; a Generator or a RandomState is used
    as it is."""
    if rng is None:
        return np.random
    if isinstance(rng, (int, np.integer)):
        return np.random.default_rng(rng)
    return rng


def _integer(rng, low: int, high: int) -> int:
    """One integer in [low, high), from a Generator (``integers``), or a RandomState or the global state
    (``randint``)."""
    draw = rng.integers if hasattr(rng, "integers") else rng.randint
    return int(draw(low, high))


def shortcut_smoothing(
    path: List[np.ndarray],
    collision_check: Callable[[np.ndarray], bool],
    max_iterations: int = 100,
    step_size: float = 0.05,
    rng: RNG = None,
) -> List[np.ndarray]:
    """
    Shortcut-based path smoothing.

    Randomly selects two waypoints and tries to connect them directly.
    If the direct connection is collision-free, removes intermediate waypoints.

    Args:
        path: Original path as list of joint configurations
        collision_check: Function that returns True if configuration is in collision
        max_iterations: Maximum smoothing iterations
        step_size: Step size for collision checking along shortcuts
        rng: Where the random waypoint pairs come from. None (the default) draws from NumPy's global random state,
            so ``np.random.seed(n)`` beforehand repeats the result; ``np.random.default_rng(n)`` (or just ``n``) gives
            the call a generator of its own that no other code can shift. See ``RNG``.

    Returns:
        Smoothed path with fewer waypoints
    """
    _validate_step_size(step_size)
    if len(path) <= 2:
        return path

    rng = make_rng(rng)
    smoothed = [np.array(q) for q in path]

    for _ in range(max_iterations):
        if len(smoothed) <= 2:
            break

        # Random indices
        i = _integer(rng, 0, len(smoothed) - 2)
        j = _integer(rng, i + 2, len(smoothed))

        # Check if direct connection is collision-free
        if _is_path_clear(smoothed[i], smoothed[j], collision_check, step_size):
            # Remove intermediate waypoints
            del smoothed[i+1:j]

    return smoothed


def _is_path_clear(
    q1: np.ndarray,
    q2: np.ndarray,
    collision_check: Callable[[np.ndarray], bool],
    step_size: float,
) -> bool:
    """Check endpoints, then the same uniform grid in midpoint-first order."""
    _validate_step_size(step_size)
    delta = q2 - q1
    dist = euclidean_distance(q1, q2)
    if collision_check(q1):
        return False
    if dist == 0:
        return True
    if collision_check(q2):
        return False

    n_steps = int(np.ceil(dist / step_size))
    if n_steps <= 1:
        return True
    pending = [(1, n_steps - 1)]
    while pending:
        left, right = pending.pop()
        mid = (left + right) // 2
        if collision_check(q1 + (mid / n_steps) * delta):
            return False
        if mid < right:
            pending.append((mid + 1, right))
        if left < mid:
            pending.append((left, mid - 1))
    return True


def _validate_step_size(step_size: float) -> None:
    if not np.isfinite(step_size) or step_size <= 0:
        raise ValueError("step_size must be finite and > 0")


def _path_array(path) -> np.ndarray:
    points = np.asarray(path, dtype=float)
    if points.ndim != 2 or not points.shape[0] or not points.shape[1]:
        raise ValueError("Path must be a nonempty array of joint configurations")
    if not np.isfinite(points).all():
        raise ValueError("Path must contain only finite values")
    # Repeated knots cause splrep to produce NaNs. Keep a stationary path as
    # one point and remove only consecutive duplicates from moving paths.
    keep = np.r_[True, np.any(np.diff(points, axis=0) != 0, axis=1)]
    return points[keep]


def spline_smoothing(
    path: List[np.ndarray],
    num_points: int = 100,
    smoothing_factor: float = 0.0,
) -> np.ndarray:
    """
    Smooth path using B-spline interpolation.

    Args:
        path: Original path as list of joint configurations
        num_points: Number of points in output path
        smoothing_factor: Spline smoothing (0 = interpolate exactly through points)

    Returns:
        Smoothed path as numpy array of shape (num_points, dof)
    """
    if not isinstance(num_points, (int, np.integer)) or num_points < 2:
        raise ValueError("num_points must be an integer >= 2")
    path_array = _path_array(path)
    n_waypoints, dof = path_array.shape

    if n_waypoints < 3:
        # Two points define only a straight line.
        t_original = np.linspace(0, 1, n_waypoints)
        t_new = np.linspace(0, 1, num_points)
        smoothed = np.zeros((num_points, dof))
        for j in range(dof):
            smoothed[:, j] = np.interp(t_new, t_original, path_array[:, j])
        return smoothed

    # Parameterize by cumulative distance
    lengths = np.linalg.norm(np.diff(path_array, axis=0), axis=1)
    distances = np.r_[0., np.cumsum(lengths)]

    t_original = distances / distances[-1]

    # Fit a B-spline to each joint. Cubic needs 4 points; a shortcut often leaves
    # only 3, and a quadratic through them still rounds the middle corner.
    degree = min(3, n_waypoints - 1)
    t_new = np.linspace(0, 1, num_points)
    from scipy import interpolate  # here, not at the top: SciPy takes ~0.5 s to load
    smoothed = np.zeros((num_points, dof))

    for j in range(dof):
        tck = interpolate.splrep(t_original, path_array[:, j], s=smoothing_factor, k=degree)
        smoothed[:, j] = interpolate.splev(t_new, tck)

    smoothed[0], smoothed[-1] = path_array[0], path_array[-1]
    return smoothed


def smooth_path(
    path: List[np.ndarray],
    collision_check: Optional[Callable[[np.ndarray], bool]] = None,
    shortcut_iterations: int = 50,
    spline_points: int = 100,
    step_size: float = 0.05,
    joint_limits: Optional[Tuple[np.ndarray, np.ndarray]] = None,
    rng: RNG = None,
) -> np.ndarray:
    """
    Full path smoothing pipeline: shortcut, then a checked smooth curve.

    A spline through the shortcut waypoints rounds every corner, which is what
    lets the robot keep moving through them. But rounding a corner means leaving
    the straight segments the planner checked: the curve can bulge into an
    obstacle or past a joint limit. So the curve is checked again, and if any
    part of it is invalid we fall back to the (already valid) polyline.

    Args:
        path: Original path from planner
        collision_check: Returns True if a configuration is in collision
            (optional; used for shortcutting and for checking the curve)
        shortcut_iterations: Number of shortcut smoothing iterations
        spline_points: Number of points in final smoothed path
        step_size: Step size for collision checking
        joint_limits: Optional ``(lower, upper)`` arrays, e.g.
            ``robot.joint_limits()``; the curve must stay inside them
        rng: The shortcutting's random generator (see ``shortcut_smoothing``): None for NumPy's global
            state, or a seed or ``np.random.default_rng(seed)`` for one of its own

    Returns:
        Smoothed path as numpy array. If the curve hits an obstacle or a limit,
        return a piecewise-linear fallback that preserves the original corners.
        The fallback may contain more than spline_points samples to preserve
        corners and the requested collision-checking resolution.

    Raises:
        ValueError: If neither the candidate nor original path is valid at
            step_size resolution, or if the input is empty/nonfinite.
    """
    _validate_step_size(step_size)
    path = _path_array(path)
    is_invalid = _validity_check(collision_check, joint_limits)

    # Step 1: Shortcut smoothing (needs a collision checker to know what's allowed)
    if collision_check is not None and shortcut_iterations > 0:
        path = shortcut_smoothing(path, is_invalid, shortcut_iterations, step_size, rng=rng)

    # Step 2: Fit a smooth curve through the remaining waypoints
    smoothed = spline_smoothing(path, spline_points)

    # Step 3: Check the curve itself; fall back to the polyline if it is invalid
    if is_invalid is not None:
        smoothed = _fix_collisions(smoothed, is_invalid, path, step_size)

    return smoothed


def _validity_check(collision_check, joint_limits):
    """Combine collision checking and joint limits into one 'is invalid?' test."""
    if joint_limits is None:
        return collision_check
    lower, upper = (np.asarray(limit, dtype=float) for limit in joint_limits)

    def is_invalid(q):
        outside_limits = np.any(q < lower) or np.any(q > upper)
        return outside_limits or (collision_check is not None and collision_check(q))

    return is_invalid


def _fix_collisions(
    smoothed_path: np.ndarray,
    collision_check: Callable[[np.ndarray], bool],
    original_path: List[np.ndarray],
    step_size: float = 0.05,
) -> np.ndarray:
    """Validate sampled edges; fall back to the original polyline on any hit."""
    if _path_is_clear(smoothed_path, collision_check, step_size):
        return smoothed_path

    points = _path_array(original_path)
    if len(points) == 1:
        fallback = np.repeat(points, len(smoothed_path), axis=0)
    else:
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        spacing = min(step_size, float(lengths.sum()) / (len(smoothed_path) - 1))
        pieces = [points[:1]]
        for a, b, length in zip(points, points[1:], lengths):
            n_steps = max(1, int(np.ceil(length / spacing)))
            pieces.append(np.linspace(a, b, n_steps + 1)[1:])
        fallback = np.vstack(pieces)

    if not _path_is_clear(fallback, collision_check, step_size):
        raise ValueError("Original path is in collision at the requested step_size resolution")
    return fallback


def _path_is_clear(path, collision_check, step_size):
    if len(path) == 1:
        return not collision_check(path[0])
    return all(_is_path_clear(a, b, collision_check, step_size) for a, b in zip(path, path[1:]))
