"""Collision and geometry regressions for path smoothing."""

import numpy as np
import pytest

from core.path_smoothing import _is_path_clear, shortcut_smoothing, smooth_path, spline_smoothing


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
