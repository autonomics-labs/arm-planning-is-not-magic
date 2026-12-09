"""toppra-lite, the pure-NumPy teaching port the browser uses, against the real toppra."""

import importlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from parameterization import toppra_lite
from parameterization import toppra_parameterization as tp

REPO = Path(__file__).resolve().parents[1]
FIXTURE = json.loads((REPO / "web" / "fixtures" / "toppra.json").read_text())


class _ArcPath:
    """The fixture's path, q(s) = [a0 s, a1 sin(pi s)] on [0, 1] (tools/export_fixtures.py)."""

    path_interval = (0.0, 1.0)
    dof = 2

    def __call__(self, s, order=0):
        a0, a1, s = FIXTURE["path"]["a0"], FIXTURE["path"]["a1"], np.asarray(s, dtype=float)
        if order == 0:
            q = [a0 * s, a1 * np.sin(np.pi * s)]
        elif order == 1:
            q = [a0 * np.ones_like(s), a1 * np.pi * np.cos(np.pi * s)]
        else:
            q = [np.zeros_like(s), -a1 * np.pi**2 * np.sin(np.pi * s)]
        return np.stack(q, axis=-1)


@pytest.mark.parametrize("case", FIXTURE["topp_cases"], ids=lambda c: f"v{c['v_max'][0]}-a{c['a_max'][0]}")
def test_the_port_reproduces_the_golden_fixture_from_real_toppra(case):
    grid = FIXTURE["path"]["grid"]
    ss = np.linspace(grid["start"], grid["stop"], grid["intervals"] + 1)
    lite = toppra_lite.algorithm.TOPPRA(
        [toppra_lite.constraint.JointVelocityConstraint(case["v_max"]),
         toppra_lite.constraint.JointAccelerationConstraint(
             case["a_max"], discretization_scheme=toppra_lite.constraint.DiscretizationType.Collocation)],
        _ArcPath(), gridpoints=ss)
    _, mvc = lite._prepare()
    np.testing.assert_allclose(mvc, case["x_mvc"], rtol=1e-6, atol=1e-9)
    np.testing.assert_allclose(lite.compute_controllable_sets()[:, 1], case["x_controllable_max"], rtol=1e-6, atol=1e-9)
    _, sd, _ = lite.compute_parameterization()
    np.testing.assert_allclose(sd, case["sd"], rtol=1e-6, atol=1e-9)
    duration = float(np.sum(2.0 * np.diff(ss) / (sd[:-1] + sd[1:])))
    assert duration == pytest.approx(case["duration"], rel=1e-6)


def _random_paths(n, seed=0):
    rng = np.random.default_rng(seed)
    return [np.cumsum(rng.uniform(-0.6, 0.6, size=(int(rng.integers(3, 9)), 6)), axis=0) for _ in range(n)]


@pytest.mark.parametrize("mode", tp.MODES)
def test_the_course_parameterizer_gives_the_same_trajectory_with_either_backend(mode, monkeypatch):
    pytest.importorskip("toppra")
    v_max, a_max = np.full(6, 1.0), np.full(6, 2.0)
    for path in _random_paths(10):
        t_real, q_real = tp.ToppraTimeParameterizer(v_max, a_max, mode=mode).compute(path)
        with monkeypatch.context() as m:
            m.setattr(tp, "_toppra", lambda: toppra_lite)
            t_lite, q_lite = tp.ToppraTimeParameterizer(v_max, a_max, mode=mode).compute(path)
        assert t_lite[-1] == pytest.approx(t_real[-1], rel=1e-5)
        np.testing.assert_allclose(q_lite, q_real, atol=1e-5)


def test_time_derivatives_match_real_toppra_and_finite_differences():
    toppra = pytest.importorskip("toppra")
    importlib.import_module("toppra.algorithm")       # toppra's submodules aren't loaded by the package itself
    importlib.import_module("toppra.constraint")

    path = _random_paths(1, seed=3)[0]
    ss = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    grid = np.linspace(0.0, ss[-1], 400)

    def solve(ta):
        constraints = [ta.constraint.JointVelocityConstraint(np.full(6, 1.0)),
                       ta.constraint.JointAccelerationConstraint(np.full(6, 2.0))]
        return ta.algorithm.TOPPRA(constraints, ta.SplineInterpolator(ss, path), gridpoints=grid,
                                   solver_wrapper="seidel", parametrizer="ParametrizeConstAccel").compute_trajectory(0, 0)

    real, lite = solve(toppra), solve(toppra_lite)
    t = np.linspace(0.0, min(real.duration, lite.duration), 301)
    for order in (0, 1, 2):
        np.testing.assert_allclose(lite(t, order), real(t, order), atol=2e-4)
    h = 1e-6
    np.testing.assert_allclose((lite(t[1:-1] + h) - lite(t[1:-1] - h)) / (2 * h), lite(t[1:-1], 1), atol=1e-4)


_WITHOUT_TOPPRA = """
import contextlib, io, json, sys, warnings
sys.modules["toppra"] = None                     # import toppra fails
import numpy as np
import scipy.interpolate                          # before faking the platform: scipy checks it on import
from parameterization import ToppraTimeParameterizer
sys.platform = {platform!r}
printed = io.StringIO()
with warnings.catch_warnings(record=True) as caught, contextlib.redirect_stdout(printed):
    warnings.simplefilter("always")
    try:
        timer = ToppraTimeParameterizer(np.full(6, 1.0), np.full(6, 2.0))
        path = np.array([np.zeros(6), np.full(6, 0.5)])
        durations = [float(timer.compute(path)[0][-1]) for _ in range(2)]   # timed twice: the note comes once
    except ImportError:
        durations = None
print(json.dumps({{"durations": durations, "printed": printed.getvalue().splitlines(),
                  "warnings": [str(w.message) for w in caught]}}))
"""


def _run_without_toppra(platform):
    out = subprocess.run([sys.executable, "-c", _WITHOUT_TOPPRA.format(platform=platform)], cwd=REPO,
                         capture_output=True, text=True, check=True)
    return json.loads(out.stdout), out.stderr


def test_in_the_browser_the_course_falls_back_to_the_port_and_says_so_once_in_plain_words():
    """Under Pyodide the port is how the course works, not a problem: one plain line, printed once per session. No
    warning (its box would point at this library's own file, not the learner's code) and no `pip install` advice
    the browser can't follow."""
    result, stderr = _run_without_toppra("emscripten")    # what sys.platform is under Pyodide
    assert len(result["durations"]) == 2 and all(d > 0 for d in result["durations"])
    assert result["printed"] == [tp.BROWSER_NOTE]
    assert "toppra-lite" in tp.BROWSER_NOTE and "pip" not in tp.BROWSER_NOTE
    assert result["warnings"] == [] and stderr == ""


def test_anywhere_else_a_missing_toppra_is_an_error_not_a_silent_switch():
    result, _ = _run_without_toppra(sys.platform)
    assert result["durations"] is None                    # ImportError: toppra is one of the course's dependencies
    assert result["printed"] == [] and not any("toppra" in w for w in result["warnings"])
