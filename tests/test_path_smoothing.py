"""Collision and geometry regressions for path smoothing."""

import importlib

import numpy as np
import pytest

from core.path_smoothing import (
    _is_path_clear,
    _validity_check,
    point_shortcut_smoothing,
    round_polyline_corners,
    shortcut_smoothing,
    smooth_path,
    spline_smoothing,
)
from planners import compute_path_length


@pytest.mark.parametrize('margin', [.02, .25])
def test_smoothing_falls_back_when_any_spline_sample_collides(margin):
    path = np.array([[0., 0.], [0., 1.], [1., 1.], [1., 0.]])

    def collision(q):
        return q[0] < -margin or q[0] > 1+margin

    result = smooth_path(path, collision, shortcut_iterations=0, spline_points=100)
    assert not any(map(collision, result))
    np.testing.assert_array_equal(result[0], path[0])
    np.testing.assert_array_equal(result[-1], path[-1])
    for corner in path:
        assert np.any(np.all(result == corner, axis=1))
    # Linear playback between returned samples must preserve the original corners.
    for a, b in zip(result, result[1:]):
        assert np.any(a == b)


def test_smoothing_checks_edges_between_output_waypoints():
    path = np.array([[0., 0.], [0., 1.], [1., 1.], [1., 0.]])

    def collision(q):
        return np.linalg.norm(q-[.5, 0.]) < .1

    # A two-sample spline looks clear at its endpoints but joins them across the disk.
    result = smooth_path(path, collision, shortcut_iterations=0, spline_points=2)
    assert len(result) > 2
    for a, b in zip(result, result[1:]):
        assert not any(collision(a+t*(b-a)) for t in np.linspace(0, 1, 21))


def test_smoothing_raises_when_original_path_is_also_blocked():
    with pytest.raises(ValueError, match='collision'):
        smooth_path([np.array([0.]), np.array([1.])], lambda q: .4 < q[0] < .6,
                    shortcut_iterations=0, spline_points=2)


def test_smoothing_preserves_stationary_path_and_checks_its_state():
    q = np.array([.2, .3])
    result = smooth_path([q], lambda q: False, shortcut_iterations=0, spline_points=5)
    np.testing.assert_array_equal(result, np.tile(q, (5, 1)))
    with pytest.raises(ValueError, match='collision'):
        smooth_path([q], lambda q: True, shortcut_iterations=0, spline_points=5)


def test_segment_checker_finds_midpoint_collision_after_endpoints():
    checked = []

    def collision(q):
        checked.append(float(q[0]))
        return q[0] == .5

    assert not _is_path_clear(np.array([0.]), np.array([1.]), collision, .1)
    assert checked == [0., 1., .5]


@pytest.mark.parametrize('distance,step', [(1., .1), (1., .3), (.02, .1)])
def test_segment_checker_preserves_complete_sampling_grid(distance, step):
    checked = []
    assert _is_path_clear(np.array([0.]), np.array([distance]), lambda q: checked.append(q[0]), step)
    steps = int(np.ceil(distance/step))
    np.testing.assert_allclose(sorted(checked), np.linspace(0, distance, steps+1))


def test_segment_checker_checks_stationary_configuration_once():
    checked = []
    q = np.array([.5])
    assert _is_path_clear(q, q, lambda q: checked.append(q[0]), .1)
    assert checked == [.5]


@pytest.mark.parametrize('step', [0., -1., np.nan, np.inf])
def test_segment_checker_rejects_invalid_resolution(step):
    with pytest.raises(ValueError, match='step_size'):
        _is_path_clear(np.array([0.]), np.array([1.]), lambda q: False, step)


def test_spline_uses_arc_length_for_unevenly_spaced_collinear_points():
    path = np.array([0., .1, 1., 1.5, 3.])[:, None]*np.array([1., 2.])
    result = spline_smoothing(path, num_points=31)
    expected = np.linspace(path[0], path[-1], 31)
    np.testing.assert_allclose(result, expected, atol=1e-12)


def test_duplicate_spline_knots_do_not_produce_nans():
    path = np.array([[0.], [0.], [1.], [2.]])
    np.testing.assert_allclose(spline_smoothing(path, 5)[:, 0], np.linspace(0, 2, 5))


def test_three_waypoint_path_gets_a_rounded_corner():
    """A shortcut often leaves 3 waypoints; the curve must round that corner, not copy it."""
    path = np.array([[0., 0.], [1., 0.], [1., 1.]])
    result = smooth_path(path, lambda q: False, shortcut_iterations=0, spline_points=50)
    np.testing.assert_array_equal(result[[0, -1]], path[[0, -1]])
    # The polyline turns 90 degrees at once; the curve turns a little at each sample.
    steps = np.diff(result, axis=0)
    cos_turn = np.sum(steps[1:] * steps[:-1], axis=1) / (
        np.linalg.norm(steps[1:], axis=1) * np.linalg.norm(steps[:-1], axis=1))
    assert np.degrees(np.arccos(np.clip(cos_turn, -1, 1))).max() < 20


def test_smoothing_falls_back_when_the_curve_leaves_joint_limits():
    # The rounded curve bulges past x = 1, which is the joint's upper limit here.
    path = np.array([[0., 0.], [1., 0.], [1., 1.]])
    limits = (np.array([-1., -1.]), np.array([1., 1.]))
    result = smooth_path(path, lambda q: False, shortcut_iterations=0, joint_limits=limits)
    assert np.all(result >= limits[0]) and np.all(result <= limits[1])
    assert np.any(np.all(result == path[1], axis=1)), "fallback keeps the original corner"


def test_joint_limits_are_checked_without_a_collision_checker():
    path = np.array([[0., 0.], [1., 0.], [1., 1.]])
    limits = (np.array([-1., -1.]), np.array([1., 1.]))
    result = smooth_path(path, joint_limits=limits)
    assert np.all(result <= limits[1])


def _zigzag(n=30):
    return [np.array([i / n, (i % 2) * 0.2]) for i in range(n + 1)]


def test_an_explicit_rng_ignores_and_leaves_alone_numpys_global_generator():
    """The new way: a generator of its own repeats a shortcut whatever else touched NumPy's global state, and draws
    nothing from it."""
    free = lambda q: False      # noqa: E731
    np.random.seed(1)
    state = np.random.get_state()[1].copy()
    first = shortcut_smoothing(_zigzag(), free, max_iterations=3, rng=5)
    assert np.array_equal(np.random.get_state()[1], state)            # nothing drawn from the global generator
    np.random.seed(2)                                                  # a different global state changes nothing
    again = shortcut_smoothing(_zigzag(), free, max_iterations=3, rng=np.random.default_rng(5))
    assert len(first) == len(again) and all(np.array_equal(a, b) for a, b in zip(first, again))
    others = {len(shortcut_smoothing(_zigzag(), free, max_iterations=3, rng=s)) for s in range(20)}
    assert len(others) > 1                                             # the seed does choose the pairs


def test_a_random_state_repeats_what_a_seeded_global_generator_gave():
    """RandomState(n) makes the picks the old code made after np.random.seed(n), so the figures, demos and pars
    published from it are reproduced exactly."""
    blocked = lambda q: 0.3 < q[0] < 0.4 and q[1] > 0.1      # noqa: E731

    def old(path, iterations, seed):                           # shortcut_smoothing before it took an rng
        np.random.seed(seed)
        out = [np.array(q) for q in path]
        for _ in range(iterations):
            if len(out) <= 2:
                break
            i = np.random.randint(0, len(out) - 2)
            j = np.random.randint(i + 2, len(out))
            if _is_path_clear(out[i], out[j], blocked, 0.05):
                del out[i + 1:j]
        return out

    def same(a, b):
        return len(a) == len(b) and all(np.array_equal(x, y) for x, y in zip(a, b))

    for seed in (0, 7, 42):
        expected = old(_zigzag(), 12, seed)
        assert same(shortcut_smoothing(_zigzag(), blocked, max_iterations=12, rng=np.random.RandomState(seed)), expected)
        # The default is the old behaviour: rng=None draws from the global state, which np.random.seed controls.
        np.random.seed(seed)
        assert same(shortcut_smoothing(_zigzag(), blocked, max_iterations=12), expected)
        np.random.seed(seed)
        smoothed = smooth_path(_zigzag(), lambda q: False, shortcut_iterations=12, spline_points=20)
        np.random.seed(seed)
        assert np.array_equal(smooth_path(_zigzag(), lambda q: False, shortcut_iterations=12, spline_points=20),
                              smoothed)



def test_smooth_path_passes_its_rng_to_the_shortcuts():
    hit = lambda q: False       # noqa: E731
    a = smooth_path(_zigzag(), hit, shortcut_iterations=5, spline_points=20, rng=3)
    b = smooth_path(_zigzag(), hit, shortcut_iterations=5, spline_points=20, rng=np.random.default_rng(3))
    assert np.array_equal(a, b)


# --- Shortcuts between points on the path, and corners rounded one by one (opt-in) ---------------------------------

# Demo 00's RRT* path in the README's hero (planners/scratch.py, seed 1, 40,000 iterations): 6.05 rad in 3 long edges.
DEMO00_RRT_STAR = np.array([
    [0.0, -1.5707963267948966, 1.5707963267948966, -1.5707963267948966, -1.5707963267948966, 0.0],
    [0.39935789307967273, -2.6970044468668886, 1.615625637373317, -1.6176026511486692, -1.2121205723739616,
     0.43327801796050125],
    [2.7105729426541703, -2.101573504933175, 1.9203947490686581, -0.9835239819995231, -0.5627417990757101,
     1.0987349481091198],
    [1.5707963267948966, -1.5707963267948966, 1.5707963267948966, -1.5707963267948966, -1.5707963267948966, 0.0],
])


@pytest.fixture(scope="module")
def demo00():
    """Demo 00's UR5 and scene, its validity check (collisions and joint limits), and its timing."""
    from core.robot_model import UR5RobotModel
    from parameterization.toppra_parameterization import ToppraTimeParameterizer

    demo = importlib.import_module("demos.00_start_here")
    robot = UR5RobotModel(collision_manager=None)
    demo.SCENE.apply_collision(robot)
    timing = ToppraTimeParameterizer(demo.UR5_VEL_LIMITS, demo.UR5_ACC_LIMITS)
    return robot, _validity_check(robot.in_collision, robot.joint_limits()), lambda path: timing.compute(path)[0][-1]


def _clear_at(path, invalid, step):
    return all(_is_path_clear(a, b, invalid, step) for a, b in zip(path, path[1:]))


def test_waypoint_shortcuts_leave_demo_00s_rrt_star_path_as_it_is_and_point_shortcuts_dont(demo00):
    """No two of the path's 4 waypoints can see each other, so 150 waypoint shortcuts remove nothing. Shortcuts
    between points on the path cut the long edges and leave less than half the length, clear at their finer step."""
    robot, invalid, _ = demo00
    assert compute_path_length(DEMO00_RRT_STAR) == pytest.approx(6.045, abs=1e-3)
    same = shortcut_smoothing(DEMO00_RRT_STAR, invalid, 150, 0.05, rng=np.random.RandomState(0))
    assert len(same) == 4 and compute_path_length(same) == compute_path_length(DEMO00_RRT_STAR)

    shorter = point_shortcut_smoothing(DEMO00_RRT_STAR, invalid, 150, 0.01, rng=0)
    assert 1.571 < compute_path_length(shorter) < 3.0          # the straight line, 1.571 rad, is blocked
    np.testing.assert_array_equal(shorter[0], DEMO00_RRT_STAR[0])
    np.testing.assert_array_equal(shorter[-1], DEMO00_RRT_STAR[-1])
    assert _clear_at(shorter, invalid, 0.01)


def test_the_shortest_path_is_not_the_fastest(demo00):
    """The shortened polyline has sharp corners, where TOPP-RA must slow the arm right down. The curve smooth_path
    fits through it is a little longer but rounds them, and takes less time."""
    robot, invalid, duration = demo00
    picks = lambda: np.random.RandomState(0)                   # noqa: E731  (the hero's picks: chapter 06's table)
    polyline = point_shortcut_smoothing(DEMO00_RRT_STAR, invalid, 150, 0.01, rng=picks())
    curve = smooth_path(DEMO00_RRT_STAR, robot.in_collision, shortcut_iterations=150, step_size=0.05,
                        joint_limits=robot.joint_limits(), rng=picks(), shortcuts="points")
    assert round(compute_path_length(polyline), 2) == 2.77 and round(compute_path_length(curve), 2) == 2.88
    assert len(curve) == 100                                   # the spline itself, not a fallback
    assert compute_path_length(curve) > compute_path_length(polyline)
    assert duration(curve) < 0.9 * duration(polyline)
    assert _clear_at(curve, invalid, 0.01)


def test_corners_rounded_one_by_one_when_the_curve_through_them_clips(demo00):
    """With this seed the spline through the shortened path hits an obstacle. Without round_corners the result is
    the sharp polyline; with it each corner gets its own curve, still clear at the fine step, and the arm is faster."""
    robot, invalid, duration = demo00
    kwargs = dict(shortcut_iterations=150, step_size=0.05, joint_limits=robot.joint_limits(), rng=0,
                  shortcuts="points")
    sharp = smooth_path(DEMO00_RRT_STAR, robot.in_collision, **kwargs)
    rounded = smooth_path(DEMO00_RRT_STAR, robot.in_collision, round_corners=True, **kwargs)
    assert len(sharp) != 100 and len(rounded) != 100           # both fell back from the spline
    assert _clear_at(rounded, invalid, 0.01)
    np.testing.assert_array_equal(rounded[[0, -1]], DEMO00_RRT_STAR[[0, -1]])
    assert duration(rounded) < 0.9 * duration(sharp)


def test_a_corner_bent_round_an_obstacle_is_rounded_outside_it():
    """The obstacle sits inside the bend, so cutting the corner hits it: the curve goes through the corner and
    swings outside instead. A corner where no curve fits stays sharp."""
    path = np.array([[0., 0.], [1., 0.], [1., 1.]])
    inside = lambda q: np.linalg.norm(q - [0.8, 0.2]) < 0.25       # noqa: E731
    rounded = round_polyline_corners(path, inside, step_size=0.01)
    assert rounded is not None and _clear_at(rounded, inside, 0.002)
    assert np.max(np.linalg.norm(np.diff(rounded, axis=0), axis=1)) <= 0.01 + 1e-12     # sampled at most spacing apart
    assert np.max(rounded[:, 0]) > 1.0 and np.min(rounded[:, 1]) < 0.0      # it went round the outside
    np.testing.assert_array_equal(rounded[[0, -1]], path[[0, -1]])

    # A smaller disc inside the bend (clear of the polyline itself) and one outside it block both curves
    walled = lambda q: np.linalg.norm(q - [0.8, 0.2]) < 0.18 or np.linalg.norm(q - [0.86, -0.09]) < 0.05  # noqa: E731
    assert _clear_at(path, walled, 0.002)
    kept = round_polyline_corners(path, walled, step_size=0.01, max_halvings=0)
    assert kept is not None and np.any(np.all(np.isclose(kept, [1., 0.]), axis=1))   # the corner itself is kept
    assert np.all(np.isclose(kept[:, 1], 0.0) | np.isclose(kept[:, 0], 1.0))         # and nothing leaves the polyline


def test_neighbouring_rounded_corners_meet_without_a_hair_width_step():
    """When the edge between two corners is the shorter edge of both, one curve ends at its middle and the next
    starts there: the same point, up to rounding. Joined by a step of 1e-16 rad, the samples stop being strictly
    increasing in arc length, and TOPP-RA's spline refuses the path (demo 00, RRT-Connect, seed 26)."""
    for seed in range(20):
        rng = np.random.default_rng(seed)
        a = rng.uniform(-1, 1, 6)
        b = a + rng.uniform(-1, 1, 6)
        c = b + rng.uniform(-0.3, 0.3, 6)                     # the short middle edge
        d = c + rng.uniform(-1, 1, 6)
        rounded = round_polyline_corners([a, b, c, d], lambda q: False, step_size=0.05)
        steps = np.linalg.norm(np.diff(rounded, axis=0), axis=1)
        assert steps.min() > 1e-6 and steps.max() <= 0.05 + 1e-12, seed
        np.testing.assert_array_equal(rounded[[0, -1]], [a, d])


def test_the_new_options_are_off_by_default():
    """Every published number comes from the defaults: waypoint shortcuts, and the polyline when the curve clips."""
    hit = lambda q: q[0] < -0.02 or q[0] > 1.02     # noqa: E731
    path = np.array([[0., 0.], [0., 1.], [1., 1.], [1., 0.]])
    default = smooth_path(path, hit, shortcut_iterations=0)
    explicit = smooth_path(path, hit, shortcut_iterations=0, shortcuts="waypoints", round_corners=False)
    np.testing.assert_array_equal(default, explicit)
    for corner in path:                                        # the fallback keeps the sharp corners
        assert np.any(np.all(default == corner, axis=1))
    with pytest.raises(ValueError, match="shortcuts"):
        smooth_path(path, hit, shortcuts="corners")


def test_point_shortcuts_check_the_pieces_of_the_edges_they_cut_into():
    """A shortcut starts partway along an edge, so the rest of that edge is sampled at new places: a wall the old
    samples stepped over is found, and the shortcut that relies on it is refused."""
    path = np.array([[0., 0.], [1., 0.], [1., 1.]])
    wall = lambda q: abs(q[0] - 0.33) < 0.004 and q[1] < 0.5     # noqa: E731
    assert _is_path_clear(path[0], path[1], wall, 0.1)          # 0.1 rad samples step over the thin wall
    result = point_shortcut_smoothing(path, wall, max_iterations=200, step_size=0.001, rng=0)
    for a, b in zip(result, result[1:]):
        if not (np.array_equal(a, path[0]) and np.array_equal(b, path[1])):
            assert _is_path_clear(a, b, wall, 0.001)


def test_point_shortcuts_never_raise_where_the_default_doesnt():
    """A planner that checked its edges every 0.05 rad can step over a wall 0.008 rad thick. Re-checked 5 times
    more finely, that edge is in collision, so "points" can't keep it: it returns the default's result instead of
    raising."""
    path = np.array([[0., 0.], [1., 0.], [1., 1.]])
    hit = lambda q: (abs(q[0] - 0.33) < 0.004 and 0 <= q[1] < 0.5) or np.linalg.norm(q - [0.625, -0.1]) < 0.07  # noqa: E731
    assert _is_path_clear(path[0], path[1], hit, 0.05) and not _is_path_clear(path[0], path[1], hit, 0.01)
    for round_corners in (False, True):                      # the spline clips the disc, so both fall back
        default = smooth_path(path, hit, shortcut_iterations=0, round_corners=round_corners)
        points = smooth_path(path, hit, shortcut_iterations=0, shortcuts="points", round_corners=round_corners)
        np.testing.assert_array_equal(points, default)


def test_when_point_shortcuts_start_over_they_make_the_defaults_own_picks():
    """Starting over as the default must draw what a fresh default call draws, whatever the point shortcuts used up:
    from a generator passed in, or from NumPy's global state."""
    path = np.array([[0., 0.], [0.15, 0.2], [0.3, -0.1], [0.45, 0.2], [0.6, -0.1], [0.75, 0.2], [0.9, -0.1],
                     [1.05, 0.2]])
    # A wall 0.008 thick across the whole space, which every path crosses, and a disc the curve clips
    hit = lambda q: abs(q[0] - 0.13) < 0.004 or np.linalg.norm(q - [0.62, 0.14]) < 0.032  # noqa: E731
    assert all(_is_path_clear(a, b, hit, 0.05) for a, b in zip(path, path[1:]))
    assert not _is_path_clear(path[0], path[1], hit, 0.01)     # the wall hides between the 0.05 samples
    kwargs = dict(shortcut_iterations=6, spline_points=50)
    for make in (lambda: np.random.RandomState(3), lambda: np.random.default_rng(3)):
        np.testing.assert_array_equal(smooth_path(path, hit, rng=make(), shortcuts="points", **kwargs),
                                      smooth_path(path, hit, rng=make(), **kwargs))
    np.random.seed(5)
    points = smooth_path(path, hit, shortcuts="points", **kwargs)
    after_points = np.random.get_state()[1].copy()
    np.random.seed(5)
    np.testing.assert_array_equal(points, smooth_path(path, hit, **kwargs))
    assert np.array_equal(np.random.get_state()[1], after_points)   # and the global state ends where the default's does
