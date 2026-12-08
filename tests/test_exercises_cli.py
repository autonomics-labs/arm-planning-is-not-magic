"""`python -m exercises check NN` must never report success for an exercise file it couldn't run.

Each test copies the exercises package into a temporary directory, breaks chapter 10's learner file there, and runs
the real command with that directory as the working directory, so the repository's own files are never touched.
Instructors grade with this command's exit code (docs/teaching_guide.md).
"""

import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

EXERCISES = Path(__file__).resolve().parents[1] / "exercises"
LEARNER = "ch10_controllers_and_execution.py"


def run_check(tmp_path, edit=None, *flags):
    shutil.copytree(EXERCISES, tmp_path / "exercises", ignore=shutil.ignore_patterns("__pycache__"))
    learner = tmp_path / "exercises" / LEARNER
    if edit:
        learner.write_text(edit(learner.read_text()))
    result = subprocess.run([sys.executable, "-m", "exercises", "check", "10", *flags], cwd=tmp_path,
                            capture_output=True, text=True, timeout=120)
    return result.returncode, result.stdout + result.stderr


def test_a_syntax_error_fails_with_the_line(tmp_path):
    code, out = run_check(tmp_path, lambda src: src + "\n\ndef broken(:\n    pass\n")
    assert code == 1, out
    assert "could not be imported" in out
    assert re.search(r"line \d+: SyntaxError", out), out
    assert str(tmp_path) in out           # it ran the copy, not the installed package
    assert "checks pass" not in out


def test_an_import_error_fails_with_the_line(tmp_path):
    code, out = run_check(tmp_path, lambda src: "import not_a_real_module\n" + src)
    assert code == 1, out
    assert "could not be imported" in out
    assert "line 1: ModuleNotFoundError: No module named 'not_a_real_module'" in out
    assert "checks pass" not in out


def test_a_wrong_answer_prints_each_hint_once_without_pytest_internals(tmp_path):
    """One line per failing check, as a screen reader reads it (#160): the hint, not pytest's `assert ... where ...`."""
    def wrong_delay_error(src):
        return src.replace('raise NotImplementedError("TODO: implement delay_error()")', "return peak_velocity")

    code, out = run_check(tmp_path, wrong_delay_error)
    assert code == 1, out
    assert out.count("2 rad/s for 30 ms covers 0.06 rad.") == 1, out
    assert "  ✗ 2 rad/s for 30 ms covers 0.06 rad." in out
    assert "where" not in out and "<function" not in out and "AssertionError" not in out, out


def test_an_error_in_the_learners_code_is_printed_once_with_its_line(tmp_path):
    def type_error(src):
        return src.replace('raise NotImplementedError("TODO: implement delay_error()")', 'return peak_velocity + "s"')

    code, out = run_check(tmp_path, type_error)
    assert code == 1, out
    line = next(i for i, text in enumerate(type_error((EXERCISES / LEARNER).read_text()).splitlines(), 1)
                if 'peak_velocity + "s"' in text)
    hints = [text for text in out.splitlines() if text.startswith("  ✗ ")]
    assert len(hints) == 1 and hints[0].startswith(f"  ✗ line {line}: TypeError:"), out


def test_a_missing_function_fails_and_is_named(tmp_path):
    def delete_delay_error(src):
        return re.sub(r"\ndef delay_error\(.*?(?=\ndef |\Z)", "\n", src, flags=re.S)

    code, out = run_check(tmp_path, delete_delay_error)
    assert code == 1, out
    assert "has no function delay_error()" in out
    assert "checks pass" not in out


def test_an_untouched_file_is_waiting_not_passing(tmp_path):
    code, out = run_check(tmp_path)
    assert code == 1, out
    assert "check(s) waiting" in out


@pytest.mark.parametrize("flags", [("--solutions",)])
def test_the_reference_solution_passes(tmp_path, flags):
    code, out = run_check(tmp_path, None, *flags)
    assert code == 0, out
    assert re.search(r"All [1-9]\d* checks pass", out), out
