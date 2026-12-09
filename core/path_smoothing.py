"""Path smoothing utilities for robot motion planning.

This module provides functions to smooth jagged paths from sampling-based
planners (RRT, PRM, etc.) to produce smoother, more natural robot motions.

The default pipeline (see ``smooth_path``) is:
    shortcut the zig-zag -> fit a smooth curve -> check that curve against
    collisions and joint limits -> fall back to the polyline if it fails.
Feed the result to ``ToppraTimeParameterizer`` and the robot sweeps through
wide, rounded corners instead of stopping at each waypoint.

Two opt-in steps shorten and round a path further (``smooth_path(..., shortcuts="points", round_corners=True)``):
``point_shortcut_smoothing`` shortcuts between points anywhere on the path, not only its waypoints, and
``round_polyline_corners`` rounds each corner on its own when the one curve through all of them hits something.
"""

import copy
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


def _replay(rng: RNG) -> Callable[[], RNG]:
    """A way to make the same draws as ``rng`` again, from where it is now: for a call that has to start over.
    The global state is put back as it was; a generator is copied; an int seed is simply reused."""
    if rng is None:
        state = np.random.get_state()

        def again():
            np.random.set_state(state)
            return None
        return again
    if isinstance(rng, (int, np.integer)):
        return lambda: rng
    saved = copy.deepcopy(rng)
    return lambda: copy.deepcopy(saved)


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


# How much more finely "points" shortcuts check their segments than the step smooth_path is given. Their shortcuts
# start and end partway along edges, so they sample those edges at new places; and the shortest shortcuts run along
# the obstacles, which is where a coarse check is likeliest to step over one (chapter 04).
POINT_SHORTCUT_REFINE = 5


def point_shortcut_smoothing(
    path: List[np.ndarray],
    collision_check: Callable[[np.ndarray], bool],
    max_iterations: int = 100,
    step_size: float = 0.01,
    rng: RNG = None,
) -> np.ndarray:
    """
    Shortcut between random points on the path, not only between its waypoints.

    ``shortcut_smoothing`` joins two waypoints. A planner with a long step leaves a few long edges, and often no
    two of their ends can see each other: on demo 00, RRT*'s 4-waypoint path loses nothing in 150 tries. This
    picks two random points anywhere along the path instead, so it can cut a corner partway along an edge
    (Geraerts & Overmars 2007 compare the two). A shortcut is kept only if it is shorter than the stretch of path
    it replaces. A last pass drops every waypoint whose two neighbours can see each other.

    Every segment it adds is checked at ``step_size``: the shortcut itself, and the two leftover pieces of the
    edges it starts and ends on, which are now sampled at new places. So if every edge of the input is clear at
    ``step_size``, so is every edge of the result.

    Args:
        path: Original path as list of joint configurations
        collision_check: Function that returns True if configuration is in collision
        max_iterations: How many random shortcuts to try
        step_size: Step size for collision checking the new segments (finer than ``shortcut_smoothing``'s:
            see ``POINT_SHORTCUT_REFINE``)
        rng: Where the random points come from, as in ``shortcut_smoothing``

    Returns:
        The shortened path, as an array of waypoints
    """
    _validate_step_size(step_size)
    points = _path_array(path)
    rng = make_rng(rng)

    for _ in range(max_iterations):
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        if len(points) <= 2 or lengths.sum() == 0:
            break
        along = np.r_[0.0, np.cumsum(lengths)]
        first, second = sorted(float(rng.random()) * along[-1] for _ in range(2))
        i, a = _point_on(points, along, first)
        j, b = _point_on(points, along, second)
        if i == j:                                             # on one edge: already straight
            continue
        replaced = (euclidean_distance(a, points[i + 1]) + float(lengths[i + 1:j].sum())
                    + euclidean_distance(points[j], b))
        if euclidean_distance(a, b) >= replaced - 1e-9:
            continue
        if (_is_path_clear(a, b, collision_check, step_size)
                and _is_path_clear(points[i], a, collision_check, step_size)
                and _is_path_clear(b, points[j + 1], collision_check, step_size)):
            points = _path_array(np.vstack([points[:i + 1], a, b, points[j + 1:]]))

    # Random shortcuts leave waypoints a hair apart where one ended near another's start. Drop every waypoint
    # whose two neighbours can see each other, so the corners left are few and far apart: room to round them.
    k = 1
    while k < len(points) - 1:
        if _is_path_clear(points[k - 1], points[k + 1], collision_check, step_size):
            points = np.delete(points, k, axis=0)
        else:
            k += 1
    return points


def _point_on(points: np.ndarray, along: np.ndarray, distance: float) -> Tuple[int, np.ndarray]:
    """The edge (index of its first waypoint) and the point ``distance`` along a polyline."""
    i = int(min(np.searchsorted(along, distance, side="right") - 1, len(points) - 2))
    fraction = (distance - along[i]) / (along[i + 1] - along[i]) if along[i + 1] > along[i] else 0.0
    return i, points[i] + fraction * (points[i + 1] - points[i])


def round_polyline_corners(
    path: List[np.ndarray],
    collision_check: Callable[[np.ndarray], bool],
    step_size: float = 0.05,
    spacing: Optional[float] = None,
    max_halvings: int = 8,
) -> Optional[np.ndarray]:
    """
    Round each corner of a polyline on its own, as far as the obstacles allow.

    A spline through all the waypoints bulges at every corner at once; near an obstacle one bulge is enough to
    lose the whole curve, and the sharp polyline is what is left. A sharp corner makes TOPP-RA slow the robot
    almost to a stop there. Here each corner gets its own small curve instead: a parabola (a quadratic Bezier
    curve) from a point ``d`` before the corner to a point ``d`` after it. The first try cuts inside the corner;
    if that hits something, the second passes through the corner and swings outside it, away from the obstacle a
    short path usually bends round. ``d`` starts at half the shorter of the corner's two edges, so neighbouring
    curves never overlap, and halves until a curve is clear; a corner where none is stays sharp.

    Args:
        path: The polyline, as a list of joint configurations
        collision_check: Function that returns True if configuration is in collision
        step_size: Step size for collision checking the result
        spacing: Distance between output samples (default ``step_size``)
        max_halvings: How many times to halve ``d`` before leaving a corner sharp

    Returns:
        The rounded path, sampled at most ``spacing`` apart, with every edge clear at ``step_size``; or None if the
        result is not clear (a straight stretch sampled at new places can step onto an obstacle the original
        samples stepped over), so the caller keeps the polyline
    """
    _validate_step_size(step_size)
    spacing = step_size if spacing is None else float(spacing)
    _validate_step_size(spacing)
    points = _path_array(path)
    if len(points) < 3:
        return None

    pieces = [points[:1]]
    for k in range(1, len(points) - 1):
        before, corner, after = points[k - 1], points[k], points[k + 1]
        d = 0.5 * min(euclidean_distance(before, corner), euclidean_distance(corner, after))
        curve = None
        for _ in range(max_halvings + 1):
            enter = corner + d * (before - corner) / euclidean_distance(before, corner)
            leave = corner + d * (after - corner) / euclidean_distance(corner, after)
            # Inside the corner first (the shorter curve); then a curve through the corner itself, which swings
            # outside it: a short path bends round an obstacle, and that obstacle is inside the bend.
            for control in (corner, 2 * corner - (enter + leave) / 2):
                # The curve moves at most 2 * (its longer control arm) per unit of t: that many samples keep them
                # at most `spacing` apart.
                arm = max(euclidean_distance(enter, control), euclidean_distance(control, leave))
                t = np.linspace(0.0, 1.0, max(2, int(np.ceil(2 * arm / spacing)) + 1))[:, None]
                candidate = (1 - t) ** 2 * enter + 2 * t * (1 - t) * control + t ** 2 * leave
                if _path_is_clear(candidate, collision_check, step_size):
                    curve = candidate
                    break
            if curve is not None:
                break
            d /= 2
        start = pieces[-1][-1]
        if curve is None:                                      # no clear curve: keep this corner sharp
            pieces.append(_straight(start, corner, spacing))
        else:
            # The last corner's curve can end where this one starts (both at the middle of the edge between them),
            # equal up to rounding: then join them there, without a step of 1e-16 that a timing spline can't take.
            if euclidean_distance(start, curve[0]) > 1e-9:
                pieces.append(_straight(start, curve[0], spacing))
            pieces.append(curve[1:])
    pieces.append(_straight(pieces[-1][-1], points[-1], spacing))

    rounded = _path_array(np.vstack(pieces))
    return rounded if _path_is_clear(rounded, collision_check, step_size) else None


def _straight(a: np.ndarray, b: np.ndarray, spacing: float) -> np.ndarray:
    """Points from just after ``a`` to ``b``, at most ``spacing`` apart."""
    n_steps = max(1, int(np.ceil(euclidean_distance(a, b) / spacing)))
    return np.linspace(a, b, n_steps + 1)[1:]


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
    shortcuts: str = "waypoints",
    round_corners: bool = False,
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
        shortcuts: ``"waypoints"`` (the default) joins pairs of waypoints (``shortcut_smoothing``);
            ``"points"`` joins pairs of points anywhere on the path (``point_shortcut_smoothing``), which also
            shortens a path made of a few long edges. With ``"points"`` everything new is checked
            ``POINT_SHORTCUT_REFINE`` times more finely than ``step_size``: the shortcuts, the curve, and the
            path's own edges if it falls back to them. If one of the path's own edges is not clear at that finer
            step (the planner checked it more coarsely), the result is what ``"waypoints"`` gives instead.
        round_corners: If the curve is invalid, round each corner of the polyline on its own
            (``round_polyline_corners``) before falling back to the sharp polyline. Off by default.

    Returns:
        Smoothed path as numpy array. If the curve hits an obstacle or a limit,
        return a piecewise-linear fallback that preserves the original corners.
        The fallback may contain more than spline_points samples to preserve
        corners and the requested collision-checking resolution.

    Raises:
        ValueError: If neither the candidate nor original path is valid at
            step_size resolution, or if the input is empty/nonfinite. With
            ``shortcuts="points"``, only where the default would raise too.
    """
    _validate_step_size(step_size)
    if shortcuts not in ("waypoints", "points"):
        raise ValueError(f"shortcuts must be 'waypoints' or 'points', got {shortcuts!r}")
    original, replay = path, _replay(rng)
    path = _path_array(path)
    is_invalid = _validity_check(collision_check, joint_limits)
    check_step = step_size / POINT_SHORTCUT_REFINE if shortcuts == "points" else step_size

    # Step 1: Shortcut smoothing (needs a collision checker to know what's allowed)
    if collision_check is not None and shortcut_iterations > 0:
        if shortcuts == "points":
            path = point_shortcut_smoothing(path, is_invalid, shortcut_iterations, check_step, rng=rng)
        else:
            path = shortcut_smoothing(path, is_invalid, shortcut_iterations, step_size, rng=rng)

    # Step 2: Fit a smooth curve through the remaining waypoints
    smoothed = spline_smoothing(path, spline_points)

    # Step 3: Check the curve itself; if it is invalid, round the corners one by one (if asked to) or fall back
    # to the polyline
    if is_invalid is not None:
        try:
            smoothed = _fix_collisions(smoothed, is_invalid, path, check_step, round_corners=round_corners)
        except ValueError:
            if shortcuts != "points":
                raise
            # The planner checked its edges more coarsely than "points" re-checks them, and one this path still
            # uses crosses something between the planner's samples. Nothing built on it can be clear at the finer
            # step, so do what the default does with the same path, and the same random picks.
            return smooth_path(original, collision_check, shortcut_iterations, spline_points, step_size,
                               joint_limits, replay(), round_corners=round_corners)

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
    round_corners: bool = False,
) -> np.ndarray:
    """Validate sampled edges; on any hit, round the corners one by one (if asked) or fall back to the polyline."""
    if _path_is_clear(smoothed_path, collision_check, step_size):
        return smoothed_path

    points = _path_array(original_path)
    if len(points) == 1:
        fallback = np.repeat(points, len(smoothed_path), axis=0)
    else:
        lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
        spacing = min(step_size, float(lengths.sum()) / (len(smoothed_path) - 1))
        if round_corners:
            rounded = round_polyline_corners(points, collision_check, step_size, spacing)
            if rounded is not None:
                return rounded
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
