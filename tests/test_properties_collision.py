"""Property-based tests for collision checking (Hypothesis).

The oracle is the slowest, most obviously correct method there is: sample points densely
along each segment and measure point distances. The fast exact formulas must agree with it.
"""

import numpy as np
import pytest

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import HealthCheck, assume, event, given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

from core.collision_manager import (  # noqa: E402
    Box,
    Cylinder,
    ShapeCollisionManager,
    Sphere,
    segment_segment_distance,
)
from core.robot_model import UR5RobotModel  # noqa: E402

FAST = settings(max_examples=150,
                suppress_health_check=[HealthCheck.too_slow, HealthCheck.filter_too_much])
ROBOT = UR5RobotModel()

coordinate = st.floats(-1, 1)
points = st.tuples(coordinate, coordinate, coordinate).map(np.array)
sizes = st.floats(0.01, 1.0)


@st.composite
def segments(draw, min_length=0.0):
    """Free segments, single points and axis-aligned segments (the formulas' edge cases)."""
    a = draw(points)
    kind = draw(st.sampled_from(["free", "point", "axis"]))
    if kind == "point":
        return a, a.copy()
    b = draw(points)
    if kind == "axis":
        b = a.copy()
        b[draw(st.integers(0, 2))] += draw(st.floats(-1, 1))
    length = np.linalg.norm(b - a)
    hypothesis.assume(length == 0 or length >= min_length)
    return a, b


@st.composite
def shapes(draw, centre_z=st.floats(-1, 1), sizes=sizes):
    centre = np.array([draw(coordinate), draw(coordinate), draw(centre_z)])
    kind = draw(st.sampled_from(["sphere", "box", "cylinder"]))
    if kind == "sphere":
        return Sphere(centre, draw(sizes))
    if kind == "box":
        return Box(centre, [draw(sizes), draw(sizes), draw(sizes)])
    return Cylinder(centre, draw(sizes), draw(sizes))


def _sampled_points(a, b, n):
    return a + np.linspace(0.0, 1.0, n)[:, None] * (b - a)


@FAST
@given(shapes(), segments())
def test_segment_distance_matches_dense_sampling(shape, segment):
    """Exact (sphere, box) and searched (cylinder) segment distances agree with sampling.

    Sampling n points can only overestimate the distance, and by at most half a spacing
    (distance changes no faster than you move), which brackets the true value.
    """
    a, b = segment
    n = 2001
    distance = type(shape).segment_distances([shape], a[None], b[None])[0, 0]
    sampled = shape.distance_to_points(_sampled_points(a, b, n)).min()
    spacing = np.linalg.norm(b - a) / (n - 1)
    assert np.isfinite(distance) and distance >= 0
    assert sampled - spacing / 2 - 1e-7 <= distance <= sampled + 1e-7


@FAST
@given(segments(min_length=1e-3), segments(min_length=1e-3))
def test_capsule_axis_distance_is_symmetric_and_matches_sampling(first, second):
    """Swapping the segments, or the ends of either, never changes their distance."""
    (a, b), (c, d) = first, second
    distance = segment_segment_distance(a.tolist(), b.tolist(), c.tolist(), d.tolist())
    for p, q, r, s in [(c, d, a, b), (b, a, c, d), (a, b, d, c), (d, c, b, a)]:
        swapped = segment_segment_distance(p.tolist(), q.tolist(), r.tolist(), s.tolist())
        assert abs(swapped - distance) <= 1e-9
    n = 301
    gaps = _sampled_points(a, b, n)[:, None] - _sampled_points(c, d, n)[None]
    sampled = np.linalg.norm(gaps, axis=-1).min()
    slack = (np.linalg.norm(b - a) + np.linalg.norm(d - c)) / (2 * (n - 1))
    assert sampled - slack - 1e-9 <= distance <= sampled + 1e-9


def _unit(v):
    return v / np.linalg.norm(v)


directions = st.tuples(coordinate, coordinate, coordinate).map(np.array).filter(
    lambda v: np.linalg.norm(v) > 0.1)


@st.composite
def nearly_degenerate_pairs(draw):
    """Pairs the closest-point formula finds hardest (issue #79): a micrometre-to-centimetre
    segment touching or near a long one, or two segments within 1e-9 to 1e-2 rad of parallel."""
    a = draw(directions) * 0.5
    u = _unit(draw(directions))
    b = a + draw(st.floats(0.01, 1.0)) * u
    if draw(st.booleans()):                                   # a tiny segment near the long one
        near = a + draw(st.floats(-0.2, 1.2)) * (b - a) + draw(st.floats(-1e-3, 1e-3)) * _unit(draw(directions))
        return a, b, near, near + 10 ** draw(st.floats(-9, -2)) * _unit(draw(directions))
    side = np.cross(u, draw(directions))                       # a nearly parallel segment
    assume(np.linalg.norm(side) > 1e-3)
    side = _unit(side)
    angle = 10 ** draw(st.floats(-9, -2))
    start = a + draw(st.floats(-0.5, 1.0)) * (b - a) + draw(st.floats(0, 0.2)) * _unit(np.cross(u, side))
    direction = np.cos(angle) * u + np.sin(angle) * side
    return a, b, start, start + draw(st.floats(-1.0, 1.0)) * direction


def _point_segment_distances(points, start, end):
    v = end - start
    t = np.clip((points - start) @ v / (v @ v), 0.0, 1.0) if v @ v > 0 else np.zeros(len(points))
    return np.linalg.norm(points - (start + t[:, None] * v), axis=1)


@FAST
@given(nearly_degenerate_pairs())
def test_capsule_axis_distance_near_degenerate_cases(pair):
    """Tiny and nearly parallel segments: symmetric, and within the documented 1 um of the
    oracle (sampled points of each segment against the exact other segment, both ways)."""
    a, b, c, d = pair
    distance = segment_segment_distance(a.tolist(), b.tolist(), c.tolist(), d.tolist())
    for p, q, r, s in [(c, d, a, b), (b, a, c, d), (a, b, d, c), (d, c, b, a)]:
        assert abs(segment_segment_distance(p.tolist(), q.tolist(), r.tolist(), s.tolist()) - distance) <= 1e-6
    n = 2001
    sampled = min(_point_segment_distances(_sampled_points(a, b, n), c, d).min(),
                  _point_segment_distances(_sampled_points(c, d, n), a, b).min())
    slack = max(np.linalg.norm(b - a), np.linalg.norm(d - c)) / (2 * (n - 1))
    assert sampled - slack - 1e-6 <= distance <= sampled + 1e-6


@pytest.mark.parametrize("long_end, short_end", [
    ([0, 0, 0.5], [2e-6, 0, 0]),      # the three cases from issue #79
    ([0, 0, 0.1], [5e-6, 0, 0]),
    ([0, 0, 0.4], [3e-6, 0, 0]),
    ([0, 0, 1.0], [0, 1e-5, 0]),
    ([0.3, 0, 0], [0, 0, 1e-6 * 1.5]),
])
def test_capsule_axis_distance_with_a_very_short_segment(long_end, short_end):
    """Regression (#79): a long segment and a micrometre one that touch it at the origin are
    0 apart in every argument order (it used to be the long segment's length in one order)."""
    origin = [0.0, 0.0, 0.0]
    for p, q, r, s in [(long_end, origin, origin, short_end), (origin, short_end, long_end, origin),
                       (origin, long_end, short_end, origin), (short_end, origin, origin, long_end)]:
        assert segment_segment_distance(p, q, r, s) <= 1e-12


@pytest.mark.parametrize("angle", [0.0, 1e-9, 1e-7, 1e-5, 1e-3])
def test_capsule_axis_distance_nearly_parallel(angle):
    """Two 1 m segments 0.1 m apart, overlapping along their length, at a tiny angle: the
    distance is the gap at their closest end, within the documented 1e-6 * length."""
    first = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
    second = ([0.2, 0.1, 0.0], [0.2 + np.cos(angle), 0.1 + np.sin(angle), 0.0])
    assert abs(segment_segment_distance(*first, *second) - 0.1) <= 1e-6
    assert abs(segment_segment_distance(*second, *first) - 0.1) <= 1e-6


def _grown(shape, factor):
    if isinstance(shape, Sphere):
        return Sphere(shape.center, shape.radius * factor)
    if isinstance(shape, Box):
        return Box(shape.center, shape.size * factor)
    return Cylinder(shape.center, shape.radius * factor, shape.height * factor)


def _oracle(manager, q, n=200):
    """(in collision?, margin): dense sampling of every capsule axis (the chain, then the joint
    housings); margin = distance from the decision boundary, so only clear-cut cases are compared."""
    starts, ends = ROBOT.capsule_segments(q)
    radii = np.concatenate((manager.link_radii, manager._housing_radii))
    margin = np.inf
    for k, radius in enumerate(radii):
        samples = _sampled_points(starts[k], ends[k], n)
        spacing = np.linalg.norm(ends[k] - starts[k]) / (n - 1)
        for shape in manager.shapes:
            gap = shape.distance_to_points(samples).min() - radius
            if gap <= 0:
                return True, -gap
            margin = min(margin, gap - spacing / 2)
        if manager.floor_z is not None and k in manager._floor_capsules:
            gap = min(starts[k][2], ends[k][2]) - radius - manager.floor_z
            if gap < 0:
                return True, -gap
            margin = min(margin, gap)
    if manager.self_collision:
        for a, b in manager._self_pairs_list + manager._housing_pairs:
            gap = segment_segment_distance(starts[a].tolist(), ends[a].tolist(),
                                           starts[b].tolist(), ends[b].tolist()) - radii[a] - radii[b]
            if gap <= 0:
                return True, -gap
            margin = min(margin, gap)
    return False, margin


joint_angles = st.lists(st.floats(-np.pi, np.pi), min_size=6, max_size=6).map(np.array)
scenes = st.lists(shapes(centre_z=st.floats(-0.2, 1.0), sizes=st.floats(0.02, 0.4)), max_size=4)
floors = st.sampled_from([0.0, None])        # random poses often dip below the floor


@settings(FAST, max_examples=120)
@given(joint_angles, scenes, st.booleans(), floors, st.randoms(use_true_random=False))
def test_in_collision_properties(q, obstacles, self_collision, floor_z, rng):
    """in_collision agrees with the oracle, ignores shape order, and is monotone in size."""
    def manager(shapes, **kwargs):
        options = dict(self_collision=self_collision, floor_z=floor_z)
        return ShapeCollisionManager(ROBOT, shapes, **{**options, **kwargs})

    hit = manager(obstacles).in_collision(q)
    event("in collision" if hit else "free")

    shuffled = list(obstacles)
    rng.shuffle(shuffled)
    assert manager(shuffled).in_collision(q) == hit

    oracle_hit, margin = _oracle(manager(obstacles), q)
    if margin > 1e-6:
        assert hit == oracle_hit

    if hit:     # bigger obstacles or fatter capsules can only collide more
        # Self-collision is left out here: which capsule pairs are checked depends on the radii.
        if manager(obstacles, self_collision=False).in_collision(q):
            bigger = [_grown(shape, 1.3) for shape in obstacles]
            assert manager(bigger, self_collision=False).in_collision(q)
            fatter = manager(obstacles, self_collision=False, link_radii=ROBOT.link_radii * 1.25)
            assert fatter.in_collision(q)
    else:       # and smaller obstacles can only collide less
        smaller = [_grown(shape, 0.7) for shape in obstacles]
        assert not manager(smaller).in_collision(q)


@FAST
@given(joint_angles)
def test_self_collision_pairs_are_symmetric(q):
    """Capsule i against j is the same question as j against i.

    Within segment_segment_distance's documented tolerance, not bit for bit: near poses like home
    several capsule axes are within 1 urad of parallel, where any closest pair is as good as another
    (error <= length * 1e-6), so the two argument orders can differ by that much. Randomized runs
    found 16 nm at q = [0, 0, 1.2e-7, 1.2e-7, 0, 0], where the bound is 0.42 um.
    """
    p = ROBOT.link_positions(q).tolist()
    manager = ShapeCollisionManager(ROBOT, [], self_collision=True)
    for a, b in manager._self_pairs_list:
        forward = segment_segment_distance(p[a], p[a + 1], p[b], p[b + 1])
        backward = segment_segment_distance(p[b], p[b + 1], p[a], p[a + 1])
        longest = max(np.linalg.norm(np.subtract(p[a + 1], p[a])), np.linalg.norm(np.subtract(p[b + 1], p[b])))
        assert abs(forward - backward) <= longest * 1e-6
