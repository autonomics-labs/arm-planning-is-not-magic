"""
Tests for ``compute(..., derivatives=True)`` on both time parameterizers, and for
``parameterization.trajectory_export`` (CSV and JointTrajectory-shaped JSON).

The returned velocities and accelerations must be the derivatives of the returned positions:
finite differences of the samples converge to them, and integrating them gives the positions
back. And they must respect the limits at every sample, which is what a controller receives.
"""

import json

import numpy as np
import pytest
from scipy.integrate import cumulative_trapezoid

from parameterization.trajectory_export import (
    joint_trajectory,
    load_joint_trajectory,
    save_csv,
    save_joint_trajectory,
)

toppra = pytest.importorskip("toppra")
from parameterization.ruckig_parameterization import RuckigTimeParameterizer  # noqa: E402
from parameterization.toppra_parameterization import ToppraTimeParameterizer  # noqa: E402

PATH = [np.zeros(6), np.array([0.3, -0.3, 0.2, -0.4, 0.1, 0.0]), np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])]
CORNER = [np.array([0., 0.]), np.array([1., 0.]), np.array([1., 1.])]
ARC = np.column_stack([np.cos(np.linspace(0, np.pi/2, 40)), np.sin(np.linspace(0, np.pi/2, 40))])
NAMES = [f"joint_{i}" for i in range(1, 7)]


def _limits(dof):
    """Different limits per joint, so a mixed-up column would show."""
    return np.linspace(0.5, 1.5, dof), np.linspace(0.8, 3.0, dof), np.linspace(5.0, 20.0, dof)


def _timed(kind, path, mode="smooth"):
    v, a, j = _limits(len(path[0]))
    if kind == "toppra":
        return ToppraTimeParameterizer(v, a, n_samples=4000, mode=mode).compute(path, derivatives=True)
    return RuckigTimeParameterizer(v, a, j).compute(path, dt=0.001, derivatives=True)


CASES = [("toppra", PATH, "smooth"), ("toppra", ARC, "smooth"), ("toppra", CORNER, "smooth"),
         ("toppra", PATH, "stop_at_waypoints"), ("toppra", CORNER, "stop_at_waypoints"),
         ("ruckig", PATH, None), ("ruckig", ARC, None), ("ruckig", CORNER, None)]
IDS = [f"{kind}-{len(path)}wp-{mode}" for kind, path, mode in CASES]


# ---------------------------------------------------------------------------
# derivatives=True
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("mode", ["smooth", "stop_at_waypoints"])
def test_toppra_without_the_flag_returns_exactly_what_it_did(mode):
    timer = ToppraTimeParameterizer(*_limits(6)[:2], mode=mode)
    plain, full = timer.compute(PATH), timer.compute(PATH, derivatives=True)
    assert len(plain) == 2 and len(full) == 4
    np.testing.assert_array_equal(plain[0], full[0])
    np.testing.assert_array_equal(plain[1], full[1])
    assert full[2].shape == full[3].shape == full[1].shape


def test_ruckig_without_the_flag_returns_exactly_what_it_did():
    timer = RuckigTimeParameterizer(*_limits(6))
    plain, full = timer.compute(PATH), timer.compute(PATH, derivatives=True)
    assert len(plain) == 2 and len(full) == 4
    np.testing.assert_array_equal(plain[0], full[0])
    np.testing.assert_array_equal(plain[1], full[1])
    assert full[2].shape == full[3].shape == full[1].shape


@pytest.mark.parametrize("kind, path, mode", CASES, ids=IDS)
def test_returned_derivatives_agree_with_finite_differences(kind, path, mode):
    t, q, qd, qdd = _timed(kind, path, mode)
    v = _limits(q.shape[1])[0]
    # Central differences of the positions approach the velocities (first order in the spacing) ...
    assert np.abs(np.gradient(q, t, axis=0) - qd).max() < 2e-3 * v.max()
    # ... and integrating the derivatives gives back the samples they came with. (Accelerations
    # jump at TOPP-RA's gridpoints and at every stop, so integrate rather than differentiate.)
    assert np.abs(q[0] + cumulative_trapezoid(qd, t, axis=0, initial=0) - q).max() < 1e-4
    assert np.abs(cumulative_trapezoid(qdd, t, axis=0, initial=0) - qd).max() < 2e-3


@pytest.mark.parametrize("kind, path, mode", CASES, ids=IDS)
def test_returned_derivatives_respect_the_limits_at_every_sample(kind, path, mode):
    t, q, qd, qdd = _timed(kind, path, mode)
    v, a, _ = _limits(q.shape[1])
    assert np.all(np.abs(qd) <= v * (1 + 1e-3))
    # TOPP-RA enforces the acceleration limit at its gridpoints; between them, on a tight curve,
    # it can overshoot by about 6 % (see ToppraTimeParameterizer's docstring). Ruckig is exact.
    slack = 0.07 if (kind, mode) == ("toppra", "smooth") else 1e-6
    assert np.all(np.abs(qdd) <= a * (1 + slack))


@pytest.mark.parametrize("kind, path, mode", CASES, ids=IDS)
def test_trajectory_starts_and_ends_at_rest_on_the_waypoints(kind, path, mode):
    t, q, qd, qdd = _timed(kind, path, mode)
    np.testing.assert_array_equal(q[[0, -1]], np.asarray(path)[[0, -1]])
    assert np.abs(qd[[0, -1]]).max() < 1e-12


@pytest.mark.parametrize("kind", ["toppra", "ruckig"])
def test_stop_at_every_waypoint_means_zero_velocity_there(kind):
    t, q, qd, _ = _timed(kind, PATH, "stop_at_waypoints")
    for waypoint in PATH:
        at = np.flatnonzero(np.all(q == waypoint, axis=1))
        assert at.size, "every waypoint is a sample"
        assert np.abs(qd[at]).max() < 1e-12


def test_the_timed_curve_is_differentiated_not_refitted():
    """The motivating case: a spline re-fitted through TOPP-RA's samples overshoots the velocity
    limit (1.0055 rad/s against 1.0 on the README's first plan); TOPP-RA's own derivatives don't."""
    from scipy.interpolate import CubicSpline

    path = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
    t, q, qd, _ = ToppraTimeParameterizer(np.ones(2), np.full(2, 2.0)).compute(path, derivatives=True)
    refitted = CubicSpline(t, q, bc_type="clamped")(np.linspace(0, t[-1], 2000), 1)
    assert np.abs(refitted).max() > 1.0 + 1e-3
    assert np.abs(qd).max() <= 1.0 + 1e-3


# ---------------------------------------------------------------------------
# Export
# ---------------------------------------------------------------------------

def test_joint_trajectory_uses_the_ros_message_field_names():
    t = np.array([0.0, 0.5, 1.25])
    q = np.arange(18.0).reshape(3, 6)
    message = joint_trajectory(t, q, q / 10, q / 100, joint_names=NAMES)
    assert set(message) == {"header", "joint_names", "points"}
    assert message["joint_names"] == NAMES
    point = message["points"][2]
    assert set(point) == {"positions", "velocities", "accelerations", "effort", "time_from_start"}
    assert point["time_from_start"] == {"sec": 1, "nanosec": 250_000_000}
    assert point["positions"] == q[2].tolist() and point["velocities"] == (q[2] / 10).tolist()
    assert point["effort"] == []


def test_joint_trajectory_leaves_missing_derivatives_empty():
    message = joint_trajectory([0.0, 1.0], np.zeros((2, 6)), joint_names=NAMES)
    assert all(p["velocities"] == [] and p["accelerations"] == [] for p in message["points"])


def test_json_round_trip_keeps_every_number(tmp_path):
    t, q, qd, qdd = ToppraTimeParameterizer(*_limits(6)[:2]).compute(PATH, derivatives=True)
    file = tmp_path / "plan.json"
    save_joint_trajectory(file, t, q, qd, qdd, joint_names=NAMES)
    json.loads(file.read_text())  # plain JSON (and so YAML), readable by any tool
    t2, q2, qd2, qdd2, names = load_joint_trajectory(file)
    assert names == NAMES
    np.testing.assert_allclose(t2, t, rtol=0, atol=1e-9)   # time_from_start is in nanoseconds
    np.testing.assert_array_equal(q2, q)
    np.testing.assert_array_equal(qd2, qd)
    np.testing.assert_array_equal(qdd2, qdd)


def test_json_round_trip_without_derivatives(tmp_path):
    file = tmp_path / "plan.json"
    save_joint_trajectory(file, [0.0, 1.0], np.ones((2, 6)), joint_names=NAMES)
    _, _, qd, qdd, _ = load_joint_trajectory(file)
    assert qd is None and qdd is None


def test_csv_has_one_named_column_per_joint_and_derivative(tmp_path):
    t, q, qd, qdd = RuckigTimeParameterizer(*_limits(6)).compute(PATH, derivatives=True)
    file = tmp_path / "plan.csv"
    save_csv(file, t, q, qd, qdd, joint_names=NAMES)
    header = file.read_text().splitlines()[0].split(",")
    assert header[:2] == ["time", "q_joint_1"] and header[7] == "qd_joint_1" and header[-1] == "qdd_joint_6"
    np.testing.assert_array_equal(np.loadtxt(file, delimiter=",", skiprows=1), np.column_stack([t, q, qd, qdd]))


@pytest.mark.parametrize("t, q, kwargs, message", [
    ([0.0, 1.0], np.zeros((2, 6)), {"joint_names": NAMES[:5]}, "one joint name per column"),
    ([0.0, 0.0], np.zeros((2, 6)), {"joint_names": NAMES}, "strictly increase"),
    ([-1.0, 0.0], np.zeros((2, 6)), {"joint_names": NAMES}, "start at or after 0"),
    ([0.0, 1e-10], np.zeros((2, 6)), {"joint_names": NAMES}, "closer than a nanosecond"),
    ([0.0, 1.0], np.zeros((3, 6)), {"joint_names": NAMES}, "one row per time stamp"),
    ([0.0, 1.0], np.zeros((2, 6)), {"qd": np.zeros((2, 5)), "joint_names": NAMES}, "same shape"),
    ([0.0, 1.0], np.full((2, 6), np.nan), {"joint_names": NAMES}, "finite"),
])
def test_export_rejects_what_a_controller_could_not_use(t, q, kwargs, message):
    with pytest.raises(ValueError, match=message):
        joint_trajectory(t, q, **kwargs)


def test_chapter_10s_export_example_writes_the_files_a_controller_reads(tmp_path, monkeypatch):
    """Chapter 10 §6 shows the file to send a real robot (#153): its snippet runs and writes both files."""
    import re
    import runpy
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    doc = (root / "docs" / "10_controllers_and_execution.md").read_text(encoding="utf-8")
    section = doc[doc.index("### Your own robot"):doc.index("## Run it")]
    snippet = re.search(r"```python\n(.*?)```", section, re.S).group(1)
    assert "07_path_vs_trajectory.md" in section, "point back to where chapter 07 introduces the export"
    (tmp_path / "snippet.py").write_text(snippet, encoding="utf-8")
    monkeypatch.chdir(tmp_path)
    monkeypatch.syspath_prepend(str(root))
    runpy.run_path(str(tmp_path / "snippet.py"), run_name="__main__")
    t, q, qd, qdd, names = load_joint_trajectory(tmp_path / "plan.json")
    assert names[0] == "shoulder_pan_joint" and q.shape == (len(t), 6) and qd is not None and qdd is not None
    assert t[-1] == pytest.approx(2.05, abs=0.005), "chapter 10 quotes demo 10's motion as 2.05 s"
    rows = np.loadtxt(tmp_path / "plan.csv", delimiter=",", skiprows=1)
    np.testing.assert_allclose(rows[:, 0], t, atol=1e-9)
    np.testing.assert_allclose(rows[:, 1:7], q, atol=1e-12)
