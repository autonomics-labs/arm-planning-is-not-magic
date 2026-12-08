"""A5 checks: DLS, reachable five-joint targets, FK limits and honest failure."""

import numpy as np
import pytest

from core.robot_model import robot_model
from exercises import check_rng, load

ex = load("A5")


@pytest.mark.parametrize("rows,joints", [(3, 5), (6, 5), (6, 7)])
def test_dls_step_including_dependent_rows(rows, joints):
    rng = check_rng(105)
    for damping in (0.001, 0.1):
        J = rng.normal(size=(rows, joints))
        J[-1] = J[0]  # projected axis tasks have dependent rows; damping must handle them
        e = rng.normal(size=rows)
        expected = J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(rows), e)
        actual = ex.dls_step(J.copy(), e.copy(), damping)
        np.testing.assert_allclose(actual, expected, rtol=1e-7, atol=1e-8,
                                   err_msg="Use J.T @ solve(J @ J.T + damping**2 * I, e); keep all task rows.")


def watched_kinematics(monkeypatch):
    """Reject out-of-limit intermediate evaluations, even when the final answer would be inside."""
    kin = robot_model("so101").kinematics
    lower, upper = kin.joint_limits()
    original = kin._chain_transforms
    seen = []

    def checked(q):
        q = np.asarray(q)
        assert q.shape == (5,) and np.isfinite(q).all(), "Every iterate must be a finite five-joint vector."
        assert np.all(q >= lower) and np.all(q <= upper), "Clip BEFORE every FK evaluation, including q0."
        seen.append(q.copy())
        return original(q)

    monkeypatch.setattr(kin, "_chain_transforms", checked)
    return kin, seen


def assert_reached(kin, answer, goal):
    assert answer is not None, "A nearby seeded target should converge; check the error sign and DLS update."
    answer = np.asarray(answer)
    lower, upper = kin.joint_limits()
    assert answer.shape == (5,) and np.isfinite(answer).all(), "Return one finite five-joint configuration."
    assert np.all(answer >= lower) and np.all(answer <= upper), "The returned solution violates joint limits."
    actual = kin.forward_kinematics(answer)
    assert np.linalg.norm(actual[:3, 3] - goal[:3, 3]) <= 1e-5, "Position error must be <= 10 micrometres."
    angle = np.arccos(np.clip(actual[:3, 2] @ goal[:3, 2], -1, 1))
    assert angle <= 1e-4, "Approach-axis angle must be <= 0.1 mrad (not the full rotation matrix)."


def test_ten_nearby_seeded_so101_targets(monkeypatch):
    kin, seen = watched_kinematics(monkeypatch)
    rng = check_rng(501)
    lower, upper = kin.joint_limits()
    for q in rng.uniform(lower + 0.2, upper - 0.2, (10, 5)):
        goal = kin.forward_kinematics(q)
        seed = q + rng.uniform(-0.03, 0.03, 5)
        original = seed.copy()
        before = len(seen)
        assert_reached(kin, ex.solve(kin, goal.copy(), seed), goal)
        assert len(seen) > before, "Evaluate FK to decide whether the task has converged."
        np.testing.assert_array_equal(seed, original, err_msg="Work on a copy: don't overwrite the caller's seed.")


def test_initial_guess_is_clipped_before_fk(monkeypatch):
    kin, seen = watched_kinematics(monkeypatch)
    lower, upper = kin.joint_limits()
    for boundary, offset in ((upper, 0.2), (lower, -0.2)):
        goal = kin.forward_kinematics(boundary)
        seen.clear()
        assert_reached(kin, ex.solve(kin, goal, boundary + offset), goal)
        assert seen, "Check the clipped initial guess with FK."


def test_unreachable_target_reports_failure(monkeypatch):
    kin, _ = watched_kinematics(monkeypatch)
    goal = np.eye(4)
    goal[:3, 3] = [1., 0., 1.]
    assert ex.solve(kin, goal, np.zeros(5)) is None, "No convergence: return None, not the last iterate."


def test_opposite_axis_is_not_convergence(monkeypatch):
    kin, _ = watched_kinematics(monkeypatch)
    goal = kin.forward_kinematics(np.zeros(5)).copy()
    goal[:3, :3] = goal[:3, :3] @ np.diag([1., -1., -1.])
    answer = ex.solve(kin, goal, np.zeros(5))
    if answer is not None:
        assert_reached(kin, answer, goal)
