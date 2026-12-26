"""Checks for exercises/ch15_production_speed.py"""

import numpy as np

from exercises import check_rng, load

ex = load("15")


def _scalar_hit(p1, p2, radii, center, sphere_radius):
    """The plain-Python answer for one configuration: ch04's clearance for each capsule."""
    for a, b, r in zip(p1, p2, radii):
        axis = b - a
        length_sq = float(axis @ axis)
        t = 0.0 if length_sq == 0.0 else min(1.0, max(0.0, float((center - a) @ axis) / length_sq))
        if np.linalg.norm(a + t * axis - center) <= r + sphere_radius:
            return True
    return False


def _capsules(rng, batch, k=5):
    p1, p2 = rng.normal(size=(batch, k, 3)), rng.normal(size=(batch, k, 3))
    return p1, p2, rng.uniform(0.02, 0.3, size=k)


def test_batch_hits_agree_with_one_configuration_at_a_time():
    rng = check_rng(0)
    p1, p2, radii = _capsules(rng, 300)
    center, sphere_radius = np.array([0.2, -0.1, 0.3]), 0.15
    got = np.asarray(ex.capsules_hit_sphere_batch(p1, p2, radii, center, sphere_radius))
    expected = [_scalar_hit(a, b, radii, center, sphere_radius) for a, b in zip(p1, p2)]
    assert got.shape == (300,), "Return one bool per configuration: shape (B,)."
    assert got.dtype == bool, "Return a bool array."
    assert 0 < sum(expected) < 300, "(the check's own sample must hold both hits and misses)"
    np.testing.assert_array_equal(got, expected, err_msg="A configuration is a hit if ANY of its capsules reaches the sphere.")


def test_a_capsule_hits_a_sphere_beside_its_middle_but_not_one_past_its_end():
    p1, p2, radii = np.array([[[0.0, 0, 0]]]), np.array([[[2.0, 0, 0]]]), np.array([0.1])
    assert ex.capsules_hit_sphere_batch(p1, p2, radii, np.array([1.0, 0.25, 0]), 0.2)[0], \
        "The sphere is 0.25 from the axis, closer than 0.1 + 0.2: a hit. Project the centre onto the segment."
    assert not ex.capsules_hit_sphere_batch(p1, p2, radii, np.array([2.5, 0.0, 0]), 0.2)[0], \
        "The sphere is 0.5 past the end: clamp the parameter to [0, 1], don't use the infinite line."


def test_touching_counts_as_a_hit():
    p1, p2, radii = np.array([[[0.0, 0, 0]]]), np.array([[[1.0, 0, 0]]]), np.array([0.25])
    assert ex.capsules_hit_sphere_batch(p1, p2, radii, np.array([0.5, 0.75, 0]), 0.5)[0], "Gap exactly 0 is a hit (<=)."


def test_a_zero_length_capsule_is_a_sphere():
    p = np.array([[[0.0, 0, 0]]])
    hit = ex.capsules_hit_sphere_batch(p, p, np.array([0.1]), np.array([0.25, 0, 0]), 0.2)
    assert not np.isnan(np.asarray(hit, dtype=float)).any() and hit[0], "Zero length: 0/0. Treat it as a point."
    assert not ex.capsules_hit_sphere_batch(p, p, np.array([0.1]), np.array([0.5, 0, 0]), 0.2)[0]


def test_batches_of_zero_and_one_work_and_inputs_are_left_alone():
    rng = check_rng(1)
    p1, p2, radii = _capsules(rng, 1)
    before = (p1.copy(), p2.copy(), radii.copy())
    assert ex.capsules_hit_sphere_batch(p1, p2, radii, np.zeros(3), 1.0).shape == (1,)
    assert ex.capsules_hit_sphere_batch(p1[:0], p2[:0], radii, np.zeros(3), 1.0).shape == (0,)
    for after, kept in zip((p1, p2, radii), before):
        np.testing.assert_array_equal(after, kept, err_msg="Don't modify the inputs in place.")


# --- edge_free_chunked: a line world where configuration (x, 0) is blocked when x is within 0.01 of a wall ---

class Spy:
    """A batch checker for configurations on the x axis. Records how many calls and how many rows it was given."""

    def __init__(self, walls=()):
        self.walls, self.calls, self.rows, self.seen = list(walls), 0, 0, []

    def __call__(self, Q):
        Q = np.asarray(Q, dtype=float)
        assert Q.ndim == 2 and Q.shape[1] == 2, "check_batch takes an (n, dof) array."
        self.calls += 1
        self.rows += len(Q)
        self.seen += [float(x) for x in Q[:, 0]]
        return np.array([not any(abs(x - w) < 0.01 for w in self.walls) for x in Q[:, 0]])


START, END = np.array([0.0, 0.0]), np.array([2.0, 0.0])        # step 0.1 gives 20 intervals: samples at 0.1 .. 2.0


def test_a_free_edge_is_free_in_at_most_two_calls_and_every_sample_but_the_start_is_checked():
    spy = Spy()
    assert ex.edge_free_chunked(spy, START, END, 0.1)
    assert spy.calls == 2 and spy.rows == 20, f"Expected 2 calls and 20 rows (every sample except q_from), got {spy.calls}, {spy.rows}."
    np.testing.assert_allclose(sorted(spy.seen), np.linspace(0.1, 2.0, 20), atol=1e-9,
                               err_msg="The samples are q_from + alpha (q_to - q_from), alpha = 1/20 .. 1; q_from is not checked.")


def test_the_end_sample_goes_first():
    spy = Spy()
    ex.edge_free_chunked(spy, START, END, 0.1, first=1)
    assert spy.seen[0] == np.float64(2.0) or abs(spy.seen[0] - 2.0) < 1e-9, "Check the end sample (alpha = 1) before any other."


def test_a_wall_at_the_end_or_the_middle_stops_after_one_call_of_first_rows():
    for wall in (2.0, 1.0):                                # the end sample, and the middle one (index 10)
        spy = Spy([wall])
        assert not ex.edge_free_chunked(spy, START, END, 0.1, first=4)
        assert spy.calls == 1 and spy.rows == 4, f"Wall at {wall}: it must be found in the first chunk of 4, one call."


def test_a_wall_near_the_start_is_only_found_by_the_second_call():
    spy = Spy([0.1])                                       # sample 1: not among the first four
    assert not ex.edge_free_chunked(spy, START, END, 0.1, first=4)
    assert spy.calls == 2 and spy.rows == 20


def test_first_chunk_size_is_respected_and_matches_brute_force_on_random_walls():
    rng = check_rng(2)
    for _ in range(40):
        walls = [float(w) for w in rng.uniform(0.0, 2.0, size=rng.integers(0, 3))]
        first = int(rng.integers(1, 8))
        spy = Spy(walls)
        verdict = ex.edge_free_chunked(spy, START, END, 0.1, first=first)
        blocked = any(abs(x - w) < 0.01 for w in walls for x in np.linspace(0.1, 2.0, 20))
        assert verdict == (not blocked), f"Walls {walls}: the verdict must equal 'no sample is blocked'."
        assert spy.calls <= 2 and spy.rows >= min(first, 20)


def test_a_zero_length_edge_needs_no_call_and_a_tiny_one_checks_only_its_end():
    spy = Spy()
    assert ex.edge_free_chunked(spy, START, START, 0.1) and spy.calls == 0, "A zero-length edge has nothing to check."
    assert ex.edge_free_chunked(spy, START, np.array([0.05, 0.0]), 0.1) and (spy.calls, spy.rows) == (1, 1), \
        "A shorter-than-step edge has one sample to check: its end."


def test_a_short_edge_with_fewer_samples_than_first_uses_one_call():
    spy = Spy()
    assert ex.edge_free_chunked(spy, START, np.array([0.25, 0.0]), 0.1, first=4)    # 3 samples
    assert spy.calls == 1 and spy.rows == 3
