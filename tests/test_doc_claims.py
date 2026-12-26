"""Claims in the chapters that a careful reader checked against their sources. Each test pins the corrected wording,
so the overstated version can't come back; where a claim can be computed, the test computes it."""

import re
from pathlib import Path

import pytest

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
    # The short mentions keep the caveat too (Theorem 3): the chapter's Result bullet and the glossary's TOPP-RA row.
    result = flat(doc("08_toppra.md").split("Result:")[1].split("---")[0])
    assert "Time-optimal, or within O(Δ) of it where a joint turns around" in result
    row = next(line for line in glossary.splitlines() if line.startswith("| **TOPP-RA** |"))
    assert "optimal, or within O(Δ) where a joint turns around, on a fine enough grid" in row


# --- #149: appendix A1 says its CHOMP objective is simpler than the paper's ------------------------------------------

def test_a1_says_its_chomp_is_simplified_and_what_the_paper_adds():
    cost = flat(doc("A1_ceres_and_trajectory_optimization.md").split("## 2. The cost")[1].split("\n## ")[0])
    assert "**This is a simplified CHOMP.**" in cost
    assert "workspace arc length" in cost and "projection" in cost and "curvature term" in cost
    assert "Ratliff et al. 2009, Eq. 4" in cost


# --- #150: chapter 12 (once A4) scopes "no continuous checking" to MoveIt's default pipeline (Bullet offers CCD) ------------------------

def test_a4_scopes_no_continuous_checking_to_moveits_default_pipeline():
    text = flat(doc("12_production_robot.md"))                     # A4's material moved into chapter 12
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


# --- #152: a k-d tree handles a wrapped joint (periodic tree) and a weighted metric (scaled coordinates) -------------

def test_a_periodic_kd_tree_finds_the_neighbour_across_the_wrap():
    import numpy as np
    from scipy.spatial import cKDTree

    points, query = np.array([[-3.1], [2.0]]), np.array([3.1])          # appendix A3's exercise 3
    assert cKDTree(points).query(query)[1] == 1                         # plain tree on raw angles: 2.0, the wrong one
    distance, index = cKDTree(points % (2 * np.pi), boxsize=2 * np.pi).query(query % (2 * np.pi))
    assert index == 0 and np.isclose(distance, 2 * np.pi - 6.2)         # -3.1, 0.083 rad away across the wrap


def test_scaling_coordinates_gives_a_kd_tree_a_weighted_metric():
    import numpy as np
    from scipy.spatial import cKDTree

    rng = np.random.default_rng(152)
    points, queries = rng.uniform(-np.pi, np.pi, (500, 6)), rng.uniform(-np.pi, np.pi, (50, 6))
    weights = np.array([4.0, 4.0, 2.0, 1.0, 0.5, 0.25])                   # heavy base joints, light wrist
    tree = cKDTree(points * np.sqrt(weights))
    for q in queries:
        brute = np.argmin(((points - q) ** 2 * weights).sum(axis=1))
        assert tree.query(q * np.sqrt(weights))[1] == brute


def test_a3_says_what_a_plain_kd_tree_cannot_do():
    text = flat(doc("A3_nearest_neighbours.md"))
    assert "or a weighted joint metric breaks that assumption" not in text
    assert "boxsize=2 * np.pi" in text and "scaled by the square root of its weight" in text
    assert "why a *plain* k-d tree cannot" in text
    assert "(poses, mixed spaces)" in text


# --- #154: plain English in chapters 07-09 for readers whose first language isn't English ----------------------------

IDIOMS = (r"\bbinds?\b", r"\bbound it\b", r"\bin charge\b", r"apples-to-apples", r"torque ripple", r"converse trap",
          r"\bcare about\b", r"the floor that")


def test_chapters_07_to_09_use_plain_words_for_the_active_limit():
    for name in ("07_path_vs_trajectory.md", "08_toppra.md", "09_ruckig_vs_toppra.md", "glossary.md"):
        text = flat(doc(name))
        found = [idiom for idiom in IDIOMS if re.search(idiom, text)]
        assert not found, f"{name}: {found}"
    assert re.search(r"^\| \*\*Active limit \(also: active or binding constraint\)\*\* \|.*\| \[08 TOPP-RA\]\(08_toppra\.md\) \|$",
                     doc("glossary.md"), re.M)



def test_the_chapters_companions_use_the_same_plain_words():
    """Notebooks 07-09 (their text, plot titles and legends) and the figures drawn for chapters 07-09."""
    import json

    for name in ("07_path_vs_trajectory", "08_timing_comparison", "09_ruckig_vs_toppra"):
        cells = json.loads((ROOT / "notebooks" / f"{name}.ipynb").read_text(encoding="utf-8"))["cells"]
        text = flat(" ".join("".join(cell["source"]) for cell in cells))
        found = [idiom for idiom in IDIOMS if re.search(idiom, text)]
        assert not found, f"notebook {name}: {found}"
    figures = (ROOT / "tools" / "make_figures.py").read_text(encoding="utf-8")
    titles = " ".join(re.findall(r"""set_title\(\s*f?["'](.*?)["']""", figures))
    assert not [idiom for idiom in IDIOMS if re.search(idiom, titles)]


# --- #155: chapter 02 states the linear algebra it uses, and the glossary defines it ---------------------------------

LINEAR_ALGEBRA = ("Condition number", "Cross product (a × b)", "Rank", "Singular values (SVD)", "Transpose (Aᵀ)")


def test_chapter_02_states_its_linear_algebra_and_the_glossary_defines_it():
    glance = flat(doc("02_forward_kinematics.md").split("## At a glance")[1].split("\n---")[0])
    assert "plus matrix multiplication, the transpose and the cross product" in glance
    for lesson in ("matrix-multiplication", "inverse-matrices", "cross-products"):
        assert f"(https://www.3blue1brown.com/lessons/{lesson})" in glance
    assert "(https://en.wikipedia.org/wiki/Transpose)" in glance              # the lessons above don't cover it
    assert "**Time:** ~25 min reading + ~20 min notebook." in glance          # the main path's time is unchanged
    glossary = doc("glossary.md")
    for term in LINEAR_ALGEBRA:
        assert re.search(rf"^\| \*\*{re.escape(term)}\*\* \|.*\| \[02 Forward kinematics\]\(02_forward_kinematics\.md\) \|$",
                         glossary, re.M), term
    readme = flat((ROOT / "README.md").read_text(encoding="utf-8"))
    who = readme.split("## Is it for me?")[1].split("<div")[0]                    # the answer on the first screen
    assert "Python and NumPy basics and vectors" in who
    assert "chapter 02 adds matrix products, the transpose and the cross product" in who


# --- Chapter 07's table: what TOPP-RA's max_deviation can move the tool by ----------------------------------------

def test_chapter_07_bounds_toppras_deviation_with_the_ur5s_largest_position_gain():
    """max_deviation bounds the joint-space norm of the deviation, so the tool can move up to σ_max(J_v) times it."""
    import numpy as np
    from scipy.optimize import minimize

    from core.robot_model import UR5RobotModel

    robot = UR5RobotModel()
    lower, upper = robot.joint_limits()

    def gain(q, h=1e-6):
        p = robot.fk(q)[:3, 3]
        jv = np.column_stack([(robot.fk(q + h * e)[:3, 3] - p) / h for e in np.eye(6)])
        return np.linalg.svd(jv, compute_uv=False)[0]

    qs = np.random.default_rng(0).uniform(lower, upper, size=(2000, 6))
    start = max(qs, key=gain)
    best = -minimize(lambda q: -gain(q), start, bounds=list(zip(lower, upper))).fun
    row = flat(doc("07_path_vs_trajectory.md")).split('| TOPP-RA, `mode="smooth"`')[1].split("\n")[0]
    assert f"at most about {best * 10:.0f} mm (the UR5's largest position gain is about {best:.2f} m per rad" in row


# --- Chapter 12: the production stack, checked against the course's own code --------------------------------------

def test_chapter_12_names_the_adapters_the_exporter_writes_in_their_order():
    """The adapters chapter 12 traces are MoveIt 2's defaults, plus Ruckig after TOTG: tools/moveit_export.py writes
    the same list into ompl_planning.yaml, so the chapter and the exported files can't drift apart."""
    exporter = (ROOT / "tools" / "moveit_export.py").read_text(encoding="utf-8")
    exported = re.findall(r"default_planning_(?:request|response)_adapters/(\w+)", exporter)
    trace = doc("12_production_robot.md").split("## 2. Demo 00's Plan")[1].split("\n## ")[0]
    named = [name for name in re.findall(r"`(\w+)`", trace) if name in exported]
    assert named == exported
    assert exported.index("AddRuckigTrajectorySmoothing") == exported.index("AddTimeOptimalParameterization") + 1


def test_chapter_12s_controller_input_is_what_the_course_writes(tmp_path):
    import json

    import numpy as np

    from parameterization.trajectory_export import save_joint_trajectory

    t, q = np.array([0.0, 0.5]), np.zeros((2, 2))
    save_joint_trajectory(tmp_path / "plan.json", t, q, q, q, joint_names=["a", "b"])
    message = json.loads((tmp_path / "plan.json").read_text())
    trace = flat(doc("12_production_robot.md"))
    for field in ("joint_names", "points"):
        assert field in message and f"`{field}`" in trace
    for field in ("positions", "velocities", "accelerations", "time_from_start"):
        assert field in message["points"][0] and f"`{field}`" in trace


def test_the_main_path_is_00_to_10_and_12_and_its_time_adds_up():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    minutes = {int(n): int(m) for n, m in re.findall(r"^\| (\d\d) \| [^|]*\| ~(\d+) min", readme, re.M)}
    main = sorted(n for n in minutes if n != 11 and n < 13)        # 13 and up: the Advanced table, not the main path
    assert main == [*range(11), 12]
    total = sum(minutes[n] for n in main)
    assert abs(total - 7 * 60) <= 15, total                         # "about 7 hours"
    assert "Main path: chapters 00–10 and 12, about 7 hours" in readme and "The whole path takes about 7 hours" in readme
    nav = (ROOT / "mkdocs.yml").read_text(encoding="utf-8")
    assert re.search(r"10_controllers_and_execution\.md\n\s+- 12 [^\n]*: 12_production_robot\.md\n", nav)
    assert "A4_moveit_bridge.md" not in nav                          # its page stays only so old links work
    assert "(12_production_robot.md)" in doc("A4_moveit_bridge.md")


# --- chapter 13: the volume table is computed, not typed ---------------------------------------------------------------

def test_ch13_volume_table_matches_ellipsoid_volume_ratio():
    import importlib

    from planners import ellipsoid_volume_ratio

    demo13 = importlib.import_module("demos.13_informed_rrt_star")
    demo00 = demo13.demo00
    table = doc("13_informed_rrt_star.md").split("## 4. Why it matters more in 6-D")[1].split("\n## ")[0]
    rows = re.findall(r"^\| (\d\.\d+) \| ([\d,]+) \| ([\d,]+) \|$", table, re.M)
    assert [r[0] for r in rows] == ["6.0", "4.0", "3.0", "2.0", "1.86"]
    full, one_turn = demo13.make_space(full=True), demo13.make_space(full=False)
    for c, in_full, in_one_turn in rows:
        for space, shown in ((full, in_full), (one_turn, in_one_turn)):
            ratio = ellipsoid_volume_ratio(demo00.Q_START, demo00.Q_GOAL, float(c), space.lower, space.upper)
            assert f"{1 / ratio:,.0f}" == shown, (c, shown)


@pytest.mark.slow
@pytest.mark.timeout(300)
def test_ch13_seed_table_and_demo_output_match_the_demo():
    import importlib
    import subprocess
    import sys

    demo13 = importlib.import_module("demos.13_informed_rrt_star")
    text = doc("13_informed_rrt_star.md")
    run_it = text.split("## Run it")[1].split("\n## ")[0]
    out = subprocess.run([sys.executable, "demos/13_informed_rrt_star.py", "--headless"], cwd=ROOT, check=True,
                         capture_output=True, text=True).stdout
    block = run_it.split("```text\n")[1].split("```")[0]
    strip = lambda t: [re.sub(r"\s*\([\d.]+ s\)", "", line).rstrip() for line in t.strip().splitlines()]  # noqa: E731
    assert strip(block) == strip(out)                           # the pasted output, minus the machine-dependent times

    space = demo13.make_space(full=False)
    table = re.findall(r"^\| (\d) \| ([\d.]+) \| ([\d.]+) \| ([\d.]+) \|$", run_it, re.M)
    assert [row[0] for row in table] == ["1", "2", "3"]
    for seed, *shown in table:
        got = [f"{demo13.cost_at(demo13.run(space, v, int(seed), 5000)[1], 15_000):.2f}" for v in demo13.VARIANTS]
        assert got == shown, (seed, got, shown)


@pytest.mark.slow
@pytest.mark.timeout(300)
def test_ch13_break_it_numbers_match_the_script():
    import importlib

    from planners import compute_path_length, informed_rrt_star

    demo13 = importlib.import_module("demos.13_informed_rrt_star")
    tip = doc("13_informed_rrt_star.md").split("> **Break it.**")[1].split("\n## ")[0]
    expected = {(True, 5): re.search(r"max_neighbors=5: (\[[^\]]+\])", tip).group(1),
                (True, 20): re.search(r"You should see:\*\* `(\[[^`]+\])`\. The samples", tip).group(1),
                (False, 20): re.search(r"You should see:\*\* `(\[[^`]+\])`\. Uniform", tip).group(1)}
    space = demo13.make_space(full=False)
    for (informed, k), want in expected.items():
        row = [round(compute_path_length(informed_rrt_star(space, demo13.demo00.Q_START, demo13.demo00.Q_GOAL,
                                                           seed=seed, max_iters=5000, timeout=1e9, informed=informed,
                                                           max_neighbors=k)[0]), 2) for seed in (1, 2, 3)]
        assert str(row) == want, (informed, k, row, want)


@pytest.mark.slow
@pytest.mark.timeout(300)
def test_ch15_seeded_numbers_match_the_demo():
    """The counts and percentages in chapter 15 are seeded, so they must equal what demo 15 prints (timings differ by
    machine and are not compared)."""
    import subprocess
    import sys

    text = doc("15_production_speed.md")
    out = subprocess.run([sys.executable, "demos/15_production_speed.py", "--headless"], cwd=ROOT, check=True,
                         capture_output=True, text=True).stdout
    assert "identical paths: True" in out

    spheres = re.findall(r"^\s+(\d)\s+[\d.]+\s+([\d.]+%)\s+(\d+)\s+(\d+)$", out, re.M)
    assert [s[0] for s in spheres] == ["1", "2", "4", "6"]
    doc_spheres = re.findall(r"^\| (\d) \| [\d.]+ \| ([\d.]+%) \| (\d+) \| (\d+) \|$", text, re.M)
    assert doc_spheres == spheres

    valid = re.findall(r"planned with (.+?)\s+solved (\d+), valid under the capsule checker\s+(\d+)", out)
    assert len(valid) == 4
    for name, solved, ok in valid:
        row = re.search(rf"^\| {re.escape(name)} \| (\d+) \| (\d+) \|$", text, re.M)
        assert row and row.group(1) == solved and abs(int(row.group(2)) - int(ok)) <= 2, (name, solved, ok)   # platforms differ by a path or two


# --- chapter 14: the tables are the demo's, the counts are the tables' ------------------------------------------------
# Seeded counts and lengths can differ a little between platforms (BLAS, scipy), so the checks that re-run something
# allow a small tolerance; the checks on the chapter's own tables and counts are exact.

def _ch14_numbers(text: str) -> list:
    return [float(x) for x in re.findall(r"[-+]?\d+\.\d+", text)]


def _ch14_demo(*args: str) -> str:
    import subprocess
    import sys

    return subprocess.run([sys.executable, "demos/14_optimization_planning.py", *args], cwd=ROOT, check=True,
                          capture_output=True, text=True).stdout


def _ch14_block(flag: str) -> str:
    """The ```text block that follows the chapter's ``flag`` command."""
    return doc("14_optimization_planning.md").split(f"14_optimization_planning.py {flag}" if flag else "14_optimization_planning.py\n```")[1].split("```text\n")[1].split("```")[0]


@pytest.mark.slow
@pytest.mark.timeout(300)
def test_ch14_compare_table_matches_the_demo():
    shown, got = _ch14_block("").strip().splitlines(), _ch14_demo().strip().splitlines()
    rows = lambda lines: [ln for ln in lines if " rad " in ln and " / " in ln]  # noqa: E731
    assert len(rows(shown)) == len(rows(got)) == 7
    for a, b in zip(rows(shown), rows(got)):
        assert a[:36] == b[:36]                                    # the method
        (_, len_a, clr_a, _), (_, len_b, clr_b, _) = _ch14_numbers(a), _ch14_numbers(b)   # time, length, clearance, TOPP-RA
        if "TrajOpt" in a:         # a dense SVD in scipy: older NumPy/SciPy end up to ~0.1 rad and ~1 cm away (CI, Python 3.10)
            assert abs(len_a - len_b) <= 0.15 and clr_b > 0, (a, b)
        else:
            assert abs(len_a - len_b) <= 0.05 and abs(clr_a - clr_b) <= 0.3, (a, b)
        if "straight" not in a:
            assert " 0 / " in a and " 0 / " in b                   # no colliding samples on a path the checker accepted
    kept = lambda lines: float(re.search(r"kept the optimised path \(([\d.]+) rad\)", "\n".join(lines)).group(1))  # noqa: E731
    assert abs(kept(shown) - kept(got)) <= 0.15
    length = {ln[:36].strip(): _ch14_numbers(ln)[1] for ln in rows(got)}   # the claims the numbers are there for
    seeded, line = length["seed + TrajOpt-lite"], length["TrajOpt-lite from the straight line"]
    assert length["seed + CHOMP"] > 3 * seeded and abs(seeded - line) <= 0.3     # the seed is forgotten, with the stronger solver
    assert 2.0 < line < 2.5 and 2.0 < seeded < 2.5, (line, seeded)


def test_ch14_disk_table_matches_the_demo():
    shown, got = _ch14_block("--toy").splitlines(), _ch14_demo("--toy").splitlines()
    rows = lambda lines: [_ch14_numbers(ln) for ln in lines if re.match(r"\s+[-+]\d\.\d\d\s", ln)]  # noqa: E731
    assert len(rows(shown)) == len(rows(got)) == 6
    for a, b in zip(rows(shown), rows(got)):
        assert a[0] == b[0] and all(abs(x - y) <= 0.02 for x, y in zip(a, b)), (a, b)   # heights [m] and clearances [cm]
    for r in rows(shown):                                          # the claim: every method keeps its seed's side
        assert all((h > 0) == (r[0] > 0) for h in r[1::2]), r


def test_ch14_wall_table_says_what_the_text_says_about_it():
    block = _ch14_block("--windows 8")
    rows = [_ch14_numbers(ln) for ln in block.splitlines() if ln.startswith("seed ")]
    assert len(rows) == 8
    through = lambda y: y > 0.25                                    # the demo's WALL_Y0  # noqa: E731
    for row in rows:
        ys = row[1::2]                                              # reach of the seed, CHOMP, STOMP, TrajOpt-lite
        assert len({through(y) for y in ys}) == 1, row              # every solver keeps its seed's route
    assert [i + 1 for i, r in enumerate(rows) if through(r[1])] == [4]       # "7 of 8 go round the end, one (seed 4) through"
    assert "7 of 8 seeds go round the end and one (seed 4)" in " ".join(doc("14_optimization_planning.md").split())


def test_ch14_sweep_counts_are_the_table_rows():
    block = _ch14_block("--sweep 12")
    rows = [ln for ln in block.splitlines() if ln.startswith("problem")]
    assert len(rows) == 12
    solved = [sum("solved" in ln.split("|")[i] and "FAILED" not in ln.split("|")[i] for ln in rows) for i in range(3)]
    for solver, count in zip(("CHOMP", "STOMP", "TrajOpt-lite"), solved):
        assert re.search(rf"^{solver}\s+{count} / 12 solved", block, re.M), (solver, count)
        assert f"**{count} / 12**" in doc("14_optimization_planning.md")


@pytest.mark.slow
@pytest.mark.timeout(300)
def test_ch14_break_it_numbers_match_the_scripts():
    import re as _re

    text = doc("14_optimization_planning.md")
    code = text.split("## Run it")[1].split("```python\n")
    stomp_script, count_script = code[1].split("```")[0], code[2].split("```")[0]
    shown = _re.search(r"```text\n([\d.]+) s, path ([\d.]+) rad.*\nclosest waypoint clearance: ([-+\d.]+) cm\n"
                       r"collision-free every 0.01 rad: (\w+)", text)
    expected = {"": (float(shown.group(2)), shown.group(4)),
                "NOISE = 0.0": (1.57, "False"), "NOISE = 1.0": (2.82, "True"), "ROLLOUTS = 2": (2.19, "True")}
    for tweak, (length, free) in expected.items():
        src = stomp_script.replace("\n\nimport", f"\n{tweak}\n\nimport", 1) if tweak else stomp_script
        out = _run_python(src)
        assert abs(float(_re.search(r"path ([\d.]+) rad", out).group(1)) - length) <= 0.05, (tweak, out)
        assert _re.search(r"every 0.01 rad: (\w+)", out).group(1) == free, (tweak, out)
    before, after = map(int, _re.search(r"(\d+) -> (\d+) colliding", _run_python(count_script)).groups())
    assert before == 33 and after <= 1, (before, after)             # "33 become 0 (seed 0; other seeds leave 0 or 1)"


def _run_python(source: str) -> str:
    import subprocess
    import sys

    return subprocess.run([sys.executable, "-c", source], cwd=ROOT, check=True, capture_output=True, text=True).stdout
