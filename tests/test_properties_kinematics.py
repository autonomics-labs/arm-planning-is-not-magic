"""Property-based tests for UR5 forward and inverse kinematics (Hypothesis).

Instead of a handful of hand-picked poses, Hypothesis generates configurations, including
the singular ones (straight elbow, aligned wrist) where analytic IK is most fragile.
"""

import numpy as np
import pytest

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import HealthCheck, given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

from core.kinematics import URDFKinematics, URKinematics  # noqa: E402

KIN = URDFKinematics()
IK = URKinematics(KIN)
LOWER, UPPER = KIN.joint_limits()

# Determinism (same examples every run) comes from the Hypothesis profile in conftest.py.
FAST = settings(max_examples=150,
                suppress_health_check=[HealthCheck.too_slow])


def _wrap(angles):
    return (np.asarray(angles) + np.pi) % (2 * np.pi) - np.pi


configurations = st.tuples(*[st.floats(float(lo), float(hi)) for lo, hi in zip(LOWER, UPPER)]).map(np.array)

# Values where the arm is singular or nearly so: q3 = 0 (straight elbow), q5 = 0 or pi
# (wrist axes 4 and 6 aligned), and roundoff-sized neighbours of those.
SINGULAR_VALUES = [0.0, 1e-15, -1e-12, 1e-10, -1e-9, 1e-6, np.pi, -np.pi, np.pi - 1e-12]


@st.composite
def near_singular_configurations(draw):
    q = draw(configurations).copy()
    for joint in draw(st.sets(st.sampled_from([1, 2, 3, 4]), min_size=1)):   # q2..q5
        q[joint] = draw(st.sampled_from(SINGULAR_VALUES))
    return q


def _check_round_trip(q):
    pose = KIN.forward_kinematics(q)
    solutions = IK.inverse_kinematics(pose)
    assert solutions.shape[1:] == (6,)
    assert np.isfinite(solutions).all()
    assert len(solutions) >= 1, f"no IK branch for the reachable pose of q={q.tolist()}"
    for branch in solutions:
        np.testing.assert_allclose(KIN.forward_kinematics(branch), pose, atol=1e-9, rtol=0)
    return solutions


@FAST
@given(configurations)
def test_every_ik_branch_reproduces_the_pose(q):
    """For any in-limit q, IK(FK(q)) is nonempty and every branch lands on the same pose."""
    solutions = _check_round_trip(q)
    # Away from singularities the branches are isolated, so q itself (mod 2 pi) is one of them.
    well_conditioned = min(abs(np.sin(q[2])), abs(np.sin(q[4]))) > 1e-3
    if well_conditioned:
        assert np.abs(_wrap(solutions - q)).max(axis=1).min() < 1e-6


@FAST
@given(near_singular_configurations())
def test_near_singular_poses_return_finite_branches(q):
    """Singular and nearly singular poses still get finite IK branches, never NaN or none.

    Regression (#78): with the wrist exactly aligned (q5 = 0 or pi), IK fixed q6 = wrist_angle
    and reported about 3.5 % of reachable poses as unreachable; just off the singularity,
    roundoff in q6 (about 1e-16 / sin q5) did the same to fully stretched arms.
    """
    _check_round_trip(q)


@pytest.mark.parametrize("q", [
    [0, 0, 0, 0, 0, 1],                       # straight up, elbow and wrist both singular
    [0.35, -1.1, 1.15, -1.25, 0.0, 0.2],      # web/fixtures/ur5_ik.json "wrist_singular"
    [1.0, -0.5, 0.3, 2.0, np.pi, -2.5],       # wrist flipped (q5 = pi)
    [0, 0, 0, 5.0, -1e-9, 0],                 # nearly singular wrist, straight arm (numpy 1.x CI)
    [-2.34992561661, np.pi, 1e-9, -1.426388049803, 1e-6, 0.472272300205],   # q5 = 1e-6
])
def test_wrist_singular_examples(q):
    """Regression (#78): each of these reachable poses used to get no IK branch at all."""
    _check_round_trip(np.array(q, dtype=float))
