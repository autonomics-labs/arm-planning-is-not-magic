"""Claims in the chapters that a careful reader checked against their sources. Each test pins the corrected wording,
so the overstated version can't come back; where a claim can be computed, the test computes it."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"


def doc(name: str) -> str:
    return (DOCS / name).read_text(encoding="utf-8")


def flat(text: str) -> str:
    """Text with line breaks folded to spaces, so a phrase can be found across a wrapped line."""
    return re.sub(r"\s+", " ", text)


# --- #148: TOPP-RA's optimality holds under Pham & Pham's conditions (Theorems 2 and 3) ------------------------------

def test_toppra_optimality_is_stated_with_the_theorems_conditions():
    section = flat(doc("08_toppra.md").split("## 10. What TOPP-RA Guarantees")[1].split("\n## ")[0])
    assert "On a fine enough grid, and if the path has no **zero-inertia point**" in section
    assert "Theorem 2" in section and "within O(Δ) of that optimum" in section and "Theorem 3" in section
    assert "TOPP-RA produces the time-optimal timing **on its grid**" not in flat(doc("08_toppra.md"))
    glossary = doc("glossary.md")
    assert re.search(r"^\| \*\*Zero-inertia point\*\* \|.*\| \[08 TOPP-RA\]\(08_toppra\.md\) \|$", glossary, re.M)


# --- #149: appendix A1 says its CHOMP objective is simpler than the paper's ------------------------------------------

def test_a1_says_its_chomp_is_simplified_and_what_the_paper_adds():
    cost = flat(doc("A1_ceres_and_trajectory_optimization.md").split("## 2. The cost")[1].split("\n## ")[0])
    assert "**This is a simplified CHOMP.**" in cost
    assert "workspace arc length" in cost and "projection" in cost and "curvature term" in cost
    assert "Ratliff et al. 2009, Eq. 4" in cost


# --- #150: A4 scopes "no continuous checking" to MoveIt's default pipeline (Bullet offers CCD) ------------------------

def test_a4_scopes_no_continuous_checking_to_moveits_default_pipeline():
    text = flat(doc("A4_moveit_bridge.md"))
    assert "MoveIt has no continuous checking" not in text
    assert "in MoveIt or in this course" not in text
    assert "MoveIt's default OMPL + FCL pipeline has no continuous checking either" in text
    assert "Bullet backend can check continuously between two states" in text
    assert "in MoveIt's default pipeline or in this course" in text


# --- #151: TOPP-RA's *path* acceleration is piecewise constant; joint acceleration isn't, on a curved path ------------

def _toppra_on(way_points, intervals=20, v_max=1.0, a_max=2.0):
    """Real toppra on a spline through `way_points`: (path, grid, sdd per interval, sd per gridpoint)."""
    import numpy as np
    import toppra
    from toppra import algorithm, constraint

    path = toppra.SplineInterpolator(np.linspace(0.0, 1.0, len(way_points)), np.asarray(way_points, dtype=float))
    dof = len(way_points[0])
    limits = [constraint.JointVelocityConstraint(np.full(dof, v_max)),
              constraint.JointAccelerationConstraint(np.full(dof, a_max),
                                                     discretization_scheme=constraint.DiscretizationType.Collocation)]
    grid = np.linspace(0.0, 1.0, intervals + 1)
    sdd, sd, _ = algorithm.TOPPRA(limits, path, gridpoints=grid, solver_wrapper="seidel").compute_parameterization(0, 0)
    return path, grid, np.asarray(sdd, dtype=float), np.asarray(sd, dtype=float)


def _joint_acceleration(path, s, sdd, sd_squared):
    """Chapter 07's chain rule: q'' = q'(s) s_ddot + q''(s) s_dot^2."""
    return path(s, 1) * sdd + path(s, 2) * sd_squared


def test_toppra_path_acceleration_is_piecewise_constant_but_joint_acceleration_is_not_on_a_curve():
    import numpy as np

    arc = [[np.cos(t), np.sin(t)] for t in np.linspace(0.0, np.pi / 2, 9)]          # a curved path
    line = [[t, 0.5 * t] for t in np.linspace(0.0, 1.0, 9)]                          # a straight one
    for way_points, curved in ((arc, True), (line, False)):
        path, grid, sdd, sd = _toppra_on(way_points)
        x = sd ** 2
        # s_ddot is one number per interval: s_dot^2 grows linearly in s across it, at slope 2 * s_ddot.
        assert np.allclose(np.diff(x) / (2.0 * np.diff(grid)), sdd, atol=1e-6)
        change = max(np.abs(_joint_acceleration(path, grid[i + 1], sdd[i], x[i + 1])
                            - _joint_acceleration(path, grid[i], sdd[i], x[i])).max() for i in range(len(sdd)))
        if curved:
            assert change > 0.2              # rad/s^2, against a_max = 2: joint acceleration varies inside an interval
        else:
            assert change < 1e-6             # on a straight segment it is constant there, as s_ddot is

    text = flat(doc("09_ruckig_vs_toppra.md")) + flat(doc("08_toppra.md"))
    assert "Acceleration is piecewise constant" not in text and "Its acceleration is piecewise constant" not in text
    assert "The **path** acceleration s̈ is piecewise constant" in text
