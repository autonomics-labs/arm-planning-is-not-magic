"""Per-class variants of the exercise checks (instructor kit): what they buy, measured.

A class seed changes the random inputs of the checks that test against many of them (chapters 01, 02, 04 and 05),
the challenges' convention: seed 0 is the public set, any other seed a variant that is the same on every machine.
A correct answer passes every variant. An answer tuned to the public inputs (here: one that memorised them) passes
the public checks and fails a variant. What it doesn't buy: copying the public reference solution still passes;
the grader's copy flag and the oral check handle that (instructor/README.md section 6).
"""

import csv
import importlib.util
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from exercises import check_rng

ROOT = Path(__file__).resolve().parents[1]
CH04 = "ch04_collision_checking"


def _check(cwd: Path, chapter: str, *flags: str) -> subprocess.CompletedProcess:
    env = {k: v for k, v in os.environ.items() if k not in ("EXERCISES_SOLUTIONS", "EXERCISES_CLASS_SEED")}
    return subprocess.run([sys.executable, "-m", "exercises", "check", chapter, *flags], cwd=cwd, env=env,
                          capture_output=True, text=True, timeout=600)


def test_class_seed_zero_keeps_the_public_inputs_and_other_seeds_are_fixed_variants(monkeypatch):
    monkeypatch.delenv("EXERCISES_CLASS_SEED", raising=False)
    assert np.array_equal(check_rng(4).uniform(size=5), np.random.default_rng(4).uniform(size=5))
    monkeypatch.setenv("EXERCISES_CLASS_SEED", "7")
    variant = check_rng(4).uniform(size=5)
    assert not np.array_equal(variant, np.random.default_rng(4).uniform(size=5))
    assert np.array_equal(variant, check_rng(4).uniform(size=5))          # the same variant every time


@pytest.mark.slow
@pytest.mark.timeout(300)      # three runs of every chapter's checks: about 12 s here, 30 s is too close on CI
def test_the_reference_solutions_pass_every_class_variant():
    for seed in ("0", "7", "12345"):
        run = _check(ROOT, "all", "--solutions", "--class-seed", seed)
        assert run.returncode == 0, run.stdout[-2000:]
        if seed != "0":
            assert f"class variant {seed}" in run.stdout


@pytest.mark.timeout(600)
def test_an_answer_tuned_to_the_public_inputs_fails_a_class_variant(tmp_path):
    # 1. Record every call chapter 04's public checks make to the reference solution.
    course = tmp_path / "course"
    shutil.copytree(ROOT / "exercises", course / "exercises", ignore=shutil.ignore_patterns("__pycache__"))
    log = tmp_path / "calls.jsonl"
    (course / "exercises" / f"{CH04}.py").write_text(f'''
import json
from exercises.solutions import {CH04} as _ref

def _recorded(name):
    def call(*args, **kwargs):
        result = getattr(_ref, name)(*args, **kwargs)
        with open({str(log)!r}, "a") as out:
            out.write(json.dumps([name, repr((args, kwargs)), repr(result)]) + "\\n")
        return result
    return call

capsule_sphere_clearance = _recorded("capsule_sphere_clearance")
capsule_hits_sphere = _recorded("capsule_hits_sphere")
''')
    assert _check(course, "04").returncode == 0
    table = {}
    for line in log.read_text().splitlines():
        name, key, result = json.loads(line)
        table[f"{name}|{key}"] = result

    # 2. A "solution" that answers exactly those inputs, and nothing else: hard-coding the public checks' answers.
    (course / "exercises" / f"{CH04}.py").write_text(f'''
import numpy as np
from numpy import array, float64, bool_
TABLE = {{k: eval(v) for k, v in {table!r}.items()}}

def capsule_sphere_clearance(*args, **kwargs):
    return TABLE.get("capsule_sphere_clearance|" + repr((args, kwargs)))

def capsule_hits_sphere(*args, **kwargs):
    return TABLE.get("capsule_hits_sphere|" + repr((args, kwargs)))
''')
    public, variant = _check(course, "04"), _check(course, "04", "--class-seed", "7")
    assert public.returncode == 0 and "All 5 checks pass" in public.stdout, public.stdout[-1500:]
    assert variant.returncode == 1 and "failing" in variant.stdout, variant.stdout[-1500:]

    # 3. The instructor kit's grader, with and without a class seed, on that submission.
    spec = importlib.util.spec_from_file_location("grade_class", ROOT / "tools" / "grade_class.py")
    grade_class = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(grade_class)
    student = tmp_path / "students" / "tuned"
    (student / "exercises").mkdir(parents=True)
    shutil.copy(course / "exercises" / f"{CH04}.py", student / "exercises")
    points = {}
    for seed in ("0", "7"):
        out = tmp_path / f"grades-{seed}.csv"
        grade_class.main(["--course", str(ROOT), "--chapters", "04", "--class-seed", seed, "--csv", str(out), str(student)])
        points[seed] = int(next(csv.DictReader(out.open(encoding="utf-8")))["ch04"])
    assert points == {"0": 10, "7": 0}

    # 4. The same answer, switching its own checks back to the public inputs: the variant still applies (the seed is
    #    read before the exercise file is imported), and the grader flags the attempt.
    sneaky = student / "exercises" / f"{CH04}.py"
    sneaky.write_text('import os\nos.environ["EXERCISES_CLASS_SEED"] = "0"\n' + sneaky.read_text(), encoding="utf-8")
    shutil.copy(sneaky, course / "exercises" / f"{CH04}.py")
    variant = _check(course, "04", "--class-seed", "7")
    assert variant.returncode == 1 and "failing" in variant.stdout, variant.stdout[-1500:]
    out = tmp_path / "grades-sneaky.csv"
    grade_class.main(["--course", str(ROOT), "--chapters", "04", "--class-seed", "7", "--csv", str(out), str(student)])
    row = next(csv.DictReader(out.open(encoding="utf-8")))
    assert int(row["ch04"]) == 0 and "EXERCISES_CLASS_SEED" in "".join(row.values()), row


@pytest.mark.parametrize("bad", ["-3", "abc", "1.5", "²"])
def test_a_class_seed_is_a_whole_number(bad, monkeypatch):
    """NumPy rejects a negative seed, so -3 would fail even the reference: say so up front, in every entry point."""
    from exercises import class_seed

    run = _check(ROOT, "04", "--solutions", "--class-seed", bad)
    assert run.returncode == 2 and "whole number" in run.stderr
    monkeypatch.setenv("EXERCISES_CLASS_SEED", bad)
    with pytest.raises(ValueError, match="whole number"):
        class_seed()
    spec = importlib.util.spec_from_file_location("grade_class", ROOT / "tools" / "grade_class.py")
    grade_class = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(grade_class)
    with pytest.raises(SystemExit):
        grade_class.main(["--course", str(ROOT), "--chapters", "04", "--class-seed", bad, str(ROOT)])


def test_the_kit_passes_a_class_seed_only_when_one_is_set():
    """COURSE_REF's grader may predate class variants (v1.3.x): CLASS_SEED=0 must not pass --class-seed to it."""
    kit = (ROOT / "instructor" / "classroom.sh").read_text(encoding="utf-8")
    assert '--class-seed "$seed"' not in kit.replace('seed_args=(--class-seed "$seed")', "")
    assert kit.count('${seed_args[@]+"${seed_args[@]}"}') == 2               # sandbox and --unsafe-host
    assert 'grep -q -- "--class-seed" "$course/tools/grade_class.py"' in kit
