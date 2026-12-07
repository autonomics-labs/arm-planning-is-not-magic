"""The acceleration step at the start and end of a TOPP-RA trajectory: a property of time-optimal timing, not a bug.

TOPP-RA is bang-bang: from rest it accelerates at the limit at once, so the acceleration jumps from 0 to a_max at
t = 0 (and back at the end, and between +a_max and -a_max at every switch). Jerk is unbounded by design (chapter 08).
These tests pin that down, check that none of our own code adds a step of its own on top, and check that the fix the
course teaches (Ruckig's jerk-limited timing, chapter 09) starts and ends with zero acceleration.
"""

import importlib
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from parameterization.ruckig_parameterization import RuckigTimeParameterizer
from parameterization.toppra_parameterization import (
    GRID_STEP,
    ToppraTimeParameterizer,
    _spline_near_polyline,
)

demo10 = importlib.import_module("demos.10_tracking_controller")
V_MAX, A_MAX = np.full(6, demo10.V_MAX), np.full(6, demo10.A_MAX)


@pytest.fixture(scope="module")
def toppra_solution():
    """TOPP-RA's own trajectory object for demo 10's waypoints, as ToppraTimeParameterizer solves it."""
    parameterizer = ToppraTimeParameterizer(V_MAX, A_MAX)
    curve = _spline_near_polyline(np.array(demo10.WAYPOINTS), parameterizer.max_deviation)
    length = curve.path_interval[1]
    return parameterizer._solve(curve, np.linspace(0.0, length, int(np.ceil(length / GRID_STEP)) + 1))


def test_toppra_starts_and_ends_at_the_acceleration_limit(toppra_solution):
    """The step is TOPP-RA's: at rest at t = 0, yet already accelerating at a_max (bang-bang)."""
    T = toppra_solution.duration
    assert np.abs(toppra_solution(0.0, 1)).max() < 1e-12 and np.abs(toppra_solution(T, 1)).max() < 1e-12
    assert np.abs(toppra_solution(0.0, 2)).max() == pytest.approx(A_MAX[0], rel=1e-4)
    assert np.abs(toppra_solution(T, 2)).max() == pytest.approx(A_MAX[0], rel=1e-4)


def test_pinning_the_endpoints_adds_no_step_of_its_own(toppra_solution):
    """compute() writes the exact waypoints into its first and last rows. If TOPP-RA's own endpoints differed, the
    overwrite would be a position jump that double differentiation turns into a huge acceleration spike."""
    T = toppra_solution.duration
    assert np.abs(toppra_solution(0.0) - demo10.WAYPOINTS[0]).max() < 1e-9
    assert np.abs(toppra_solution(T) - demo10.WAYPOINTS[-1]).max() < 1e-9


def test_the_controller_feedforward_gets_no_bigger_step_than_the_plan():
    """Demo 10 differentiates the sampled reference. At the ends that smears TOPP-RA's step over two samples (half,
    then nearly all of a_max) and never amplifies it; it stays within TOPP-RA's limit (+ the gridpoint overshoot)."""
    t, q = demo10.planned_trajectory()
    _, qd_cmd, qdd_cmd = demo10.what_the_controller_receives(t, q, 0.0, 0.0)
    assert np.abs(qdd_cmd).max() <= 1.07 * A_MAX[0]                      # ToppraTimeParameterizer: about 6 % between gridpoints
    for end in (qdd_cmd[:3], qdd_cmd[-3:][::-1]):                        # first and last three samples
        peaks = np.abs(end).max(axis=1)
        assert peaks[0] == pytest.approx(A_MAX[0] / 2, rel=0.01)       # half a step: the one-sided difference
        assert peaks[0] < peaks[1] < peaks[2] <= A_MAX[0] * (1 + 1e-3)
    assert np.abs(qd_cmd[0]).max() < 0.002 and np.abs(qd_cmd[-1]).max() < 0.002   # rad/s: 0.5 * a_max * DT


@pytest.mark.parametrize("j_max", [10.0, 30.0])
def test_a_jerk_limited_reference_has_no_step(j_max):
    """The fix the course teaches: Ruckig starts and ends with zero acceleration, and its jerk stays bounded."""
    t, q = demo10.planned_trajectory(jerk_limit=j_max)
    assert np.allclose(np.diff(t), demo10.DT, rtol=1e-3) and np.allclose(q[0], demo10.WAYPOINTS[0])
    assert np.allclose(q[-1], demo10.WAYPOINTS[-1])
    _, qd, qdd = demo10.what_the_controller_receives(t, q, 0.0, 0.0)
    ramp = j_max * 5 * demo10.DT                                      # acceleration grows at most j_max per second
    assert np.abs(qdd[:3]).max() < ramp and np.abs(qdd[-3:]).max() < ramp   # TOPP-RA: 1.5, 2.25, 3 rad/s^2
    jerk = np.gradient(qdd, demo10.DT, axis=0)
    assert np.abs(jerk).max() <= 1.15 * j_max                         # finite differences of a 1 kHz resample


def test_ruckig_reports_zero_acceleration_at_every_waypoint():
    t, q = RuckigTimeParameterizer(V_MAX, A_MAX, np.full(6, 10.0)).compute(demo10.WAYPOINTS, dt=demo10.DT)
    for waypoint in demo10.WAYPOINTS:
        k = int(np.argmin(np.abs(q - waypoint).max(axis=1)))
        assert np.abs(q[k] - waypoint).max() < 1e-9                   # every waypoint is sampled exactly
        if 0 < k < len(t) - 1:
            v_before = (q[k] - q[k - 1]) / (t[k] - t[k - 1])
            v_after = (q[k + 1] - q[k]) / (t[k + 1] - t[k])
            assert np.abs(v_before).max() < 1e-3 and np.abs(v_after).max() < 1e-3   # a full stop, no corner


def test_demo10_prints_which_timing_it_tracks(capsys, monkeypatch):
    monkeypatch.setattr("sys.argv", ["demo10", "--headless", "--jerk-limit", "10"])
    demo10.main()
    out = capsys.readouterr().out
    assert "Ruckig, j_max 10 rad/s^3" in out and "2.73 s" in out
    monkeypatch.setattr("sys.argv", ["demo10", "--headless"])
    demo10.main()
    assert "TOPP-RA: the acceleration jumps, unbounded jerk" in capsys.readouterr().out


def _ruckig_loaded_after(statement):
    code = f"{statement}; import sys; print('ruckig' in sys.modules)"
    root = Path(__file__).resolve().parents[1]
    out = subprocess.run([sys.executable, "-c", code], cwd=root, capture_output=True, text=True, check=True)
    return out.stdout.strip() == "True"


def test_demo10_imports_ruckig_only_for_the_jerk_limit():
    """Notebook 10 imports demo 10, and a browser Python may have no Ruckig: the demo must not import it unless
    --jerk-limit is used (the parameterization package itself loads Ruckig lazily from v1.2's D4 on)."""
    assert _ruckig_loaded_after("import importlib; importlib.import_module('demos.10_tracking_controller')") == \
        _ruckig_loaded_after("import parameterization")
