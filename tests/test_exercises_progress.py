"""`python -m exercises progress`: every chapter's state and the challenges against par, read from the files now.

One copy of the exercises package holds a mix of states (solved, half done, wrong, broken, untouched), and the real
command runs there, so the repository's own files are never touched.
"""

import re
import shutil
import subprocess
import sys
from pathlib import Path

EXERCISES = Path(__file__).resolve().parents[1] / "exercises"


def _last_function_body(source: str, body: str) -> str:
    """Replace the body of the file's last top-level function with ``body`` (indented one level)."""
    start = list(re.finditer(r"^def .*?:\n", source, re.M | re.S))[-1].end()
    return source[:start] + f"    {body}\n"


def _run(tmp_path, *args, env_extra=None):
    import os
    env = {k: v for k, v in os.environ.items() if k != "EXERCISES_SOLUTIONS"} | (env_extra or {})
    return subprocess.run([sys.executable, "-m", "exercises", "progress", *args], cwd=tmp_path, env=env,
                          capture_output=True, text=True, timeout=300)


def _files(root: Path) -> set:
    return {p.relative_to(root) for p in root.rglob("*") if "__pycache__" not in p.parts}


def test_progress_reports_each_chapters_state_and_stores_nothing(tmp_path):
    shutil.copytree(EXERCISES, tmp_path / "exercises", ignore=shutil.ignore_patterns("__pycache__"))
    ex, sol = tmp_path / "exercises", tmp_path / "exercises" / "solutions"
    shutil.copy(sol / "ch01_configuration_space.py", ex)                                    # solved
    (ex / "ch05_sampling_based_planning.py").write_text(                                    # half done
        _last_function_body((sol / "ch05_sampling_based_planning.py").read_text(), 'raise NotImplementedError("later")'))
    (ex / "ch07_path_vs_trajectory.py").write_text(                                         # wrong
        _last_function_body((sol / "ch07_path_vs_trajectory.py").read_text(), "return None"))
    (ex / "ch04_collision_checking.py").write_text("def broken(:\n    pass\n")              # can't import
    before = _files(tmp_path)

    run = _run(tmp_path)
    out = run.stdout
    assert run.returncode == 0, run.stderr
    lines = {m.group(1): m.group(2) for m in re.finditer(r"^  (\d\d)  .{34} (.+)$", out, re.M)}
    assert lines["01"].startswith("✓ done (")
    assert re.fullmatch(r"… \d+ of \d+ checks pass, \d+ not started", lines["05"]), lines["05"]
    assert re.fullmatch(r"✗ \d+ of \d+ checks failing", lines["07"]), lines["07"]
    assert lines["04"].startswith("✗ can't import: line 1: SyntaxError"), lines["04"]
    assert lines["02"] == lines["10"] == "· not started"
    assert "Main path (01-10): 1 of 10 chapters done." in out
    assert "Next: chapter 02  (python -m exercises check 02)" in out
    assert re.search(r"^  fewest-checks +behind par: \d+ vs \d+ collision checks$", out, re.M), out
    assert "  01  Configuration space " in out                         # titles come from the exercise files
    assert _files(tmp_path) == before                                   # nothing is stored


def test_with_the_reference_solutions_everything_is_done_and_at_par(tmp_path):
    shutil.copytree(EXERCISES, tmp_path / "exercises", ignore=shutil.ignore_patterns("__pycache__"))
    out = _run(tmp_path, env_extra={"EXERCISES_SOLUTIONS": "1"}).stdout
    assert "read from the reference solutions" in out
    assert "Main path (01-10): 10 of 10 chapters done." in out
    assert out.count("= par:") == 3, out
    assert "Next: the main path is done." in out


def test_work_in_progress_never_crashes_the_overview(tmp_path):
    """A half-written challenge entry or capstone is a line in the report, and the rest still prints."""
    shutil.copytree(EXERCISES, tmp_path / "exercises", ignore=shutil.ignore_patterns("__pycache__"))
    with open(tmp_path / "exercises" / "my_challenges.py", "a", encoding="utf-8") as f:
        f.write("\ndef broken(:\n")
    capstone = tmp_path / "exercises" / "my_capstone.py"
    if capstone.exists():                                         # v1.3 and later
        capstone.write_text(capstone.read_text(encoding="utf-8") + "\ndef broken(:\n", encoding="utf-8")
    run = _run(tmp_path)
    assert run.returncode == 0, run.stderr
    assert "✗ can't run: SyntaxError" in run.stdout and "Next: chapter 01" in run.stdout
    assert "pick_and_place:" not in run.stdout                   # the helpers' line already says it can't import


def test_a_written_function_that_keeps_a_not_implemented_case_is_written(tmp_path):
    from exercises.progress import stub_untouched
    stub, written = tmp_path / "stub.py", tmp_path / "written.py"
    stub.write_text('def f(x):\n    """Doc."""\n    raise NotImplementedError("f: write me")\n')
    written.write_text("def f(x):\n    if x:\n        return 1\n    raise NotImplementedError('x == 0')\n")
    assert stub_untouched(stub, "f") is True and stub_untouched(written, "f") is False
    (tmp_path / "bad.py").write_text("def f(:\n")
    assert stub_untouched(tmp_path / "bad.py", "f") is None
