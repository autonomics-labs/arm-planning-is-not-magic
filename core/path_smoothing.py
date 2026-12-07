"""Path smoothing utilities for robot motion planning.

This module provides functions to smooth jagged paths from sampling-based
planners (RRT, PRM, etc.) to produce smoother, more natural robot motions.
"""

from typing import Callable, List, Optional

import numpy as np
from scipy import interpolate


def shortcut_smoothing(
    path: List[np.ndarray],
    collision_check: Callable[[np.ndarray], bool],
    max_iterations: int = 100,
    step_size: float = 0.05,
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

    Returns:
        Smoothed path with fewer waypoints
    """
    _validate_step_size(step_size)
    if len(path) <= 2:
        return path

    smoothed = [np.array(q) for q in path]

    for _ in range(max_iterations):
        if len(smoothed) <= 2:
            break

        # Random indices
        i = np.random.randint(0, len(smoothed) - 2)
        j = np.random.randint(i + 2, len(smoothed))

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
    dist = np.linalg.norm(delta)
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

    if n_waypoints < 4:
        # Not enough points for spline, use linear interpolation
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

    # Fit B-spline to each joint
    t_new = np.linspace(0, 1, num_points)
    smoothed = np.zeros((num_points, dof))

    for j in range(dof):
        # Create B-spline representation
        tck = interpolate.splrep(t_original, path_array[:, j], s=smoothing_factor, k=3)
        smoothed[:, j] = interpolate.splev(t_new, tck)

    smoothed[0], smoothed[-1] = path_array[0], path_array[-1]
    return smoothed


def smooth_path(
    path: List[np.ndarray],
    collision_check: Optional[Callable[[np.ndarray], bool]] = None,
    shortcut_iterations: int = 50,
    spline_points: int = 100,
    step_size: float = 0.05,
) -> np.ndarray:
    """
    Full path smoothing pipeline: shortcut + spline smoothing.

    Args:
        path: Original path from planner
        collision_check: Collision checking function (optional, for shortcutting)
        shortcut_iterations: Number of shortcut smoothing iterations
        spline_points: Number of points in final smoothed path
        step_size: Step size for collision checking

    Returns:
        Smoothed path as numpy array. If smoothing introduces a collision,
        return a piecewise-linear fallback that preserves the original corners.
        The fallback may contain more than spline_points samples to preserve
        corners and the requested collision-checking resolution.

    Raises:
        ValueError: If neither the candidate nor original path is clear at
            step_size resolution, or if the input is empty/nonfinite.
    """
    _validate_step_size(step_size)
    path = _path_array(path)
    # Step 1: Shortcut smoothing (if collision checker provided)
    if collision_check is not None and shortcut_iterations > 0:
        path = shortcut_smoothing(path, collision_check, shortcut_iterations, step_size)

    # Step 2: Spline smoothing
    smoothed = spline_smoothing(path, spline_points)

    # Step 3: If collision checker provided, verify and fix any collisions
    if collision_check is not None:
        smoothed = _fix_collisions(smoothed, collision_check, path, step_size)

    return smoothed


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
