"""The instructor kit: the class grader, classroom.sh collect, and the slide/handout generators."""

import csv
import importlib.util
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


grade_class = _load("grade_class")
materials = _load("teaching_materials")

CH01 = "ch01_configuration_space.py"
STUB = (ROOT / "exercises" / CH01).read_text()
REFERENCE = (ROOT / "exercises" / "solutions" / CH01).read_text()


def _student(base: Path, name: str, ch01: str | None = None, extra: dict | None = None) -> Path:
    """A student checkout: the course's exercises folder, their ch01, and any extra files (path -> text)."""
    folder = base / name
    shutil.copytree(ROOT / "exercises", folder / "exercises", ignore=shutil.ignore_patterns("__pycache__"))
    if ch01 is not None:
        (folder / "exercises" / CH01).write_text(ch01)
    for path, text in (extra or {}).items():
        (folder / path).parent.mkdir(parents=True, exist_ok=True)
        (folder / path).write_text(text)
    return folder


def _reformatted(source: str) -> str:
    source = re.sub(r"#[^\n]*", "", source).replace("    ", "  ")
    return re.sub(r'"""(.|\n)*?"""', '"""My own words."""', source)


# --- grade_class.py ---------------------------------------------------------------------------------------------

def test_copy_flags_see_through_comments_docstrings_and_layout_but_not_other_code(tmp_path):
    reference = ROOT / "exercises" / "solutions" / CH01
    assert grade_class.flags_for(_reformatted(REFERENCE), reference) == "same code as the reference solution"
    assert grade_class.flags_for("from exercises.solutions.ch01_configuration_space import *\n", reference) == (
        "imports the reference solution")
    assert grade_class.flags_for(STUB, reference) == ""
    assert grade_class.flags_for("# wait until all checks pass\ndef f():\n    return 1\n", reference) == ""
    assert "checks pass" in grade_class.flags_for('print("All checks pass")\n', reference)
    renamed = REFERENCE.replace("def ", "def my_")
    assert "same code" not in grade_class.flags_for(renamed, reference)

    extra_student = _student(tmp_path, "extra", None, {"exercises/ch01_bogus.py": "x = 1\n"})
    into = grade_class.work_folder(ROOT, extra_student, tmp_path / "work")
    assert not (into / "exercises" / "ch01_bogus.py").exists()


def test_no_course_exercise_or_solution_file_trips_the_tamper_flag():
    for folder in (ROOT / "exercises", ROOT / "exercises" / "solutions"):
        for path in folder.glob("*.py"):
            if grade_class.STUDENT_FILE.fullmatch(path.name):
                assert not grade_class.TOUCHES_CHECKER.search(path.read_text()), path


@pytest.mark.timeout(300)
def test_the_grader_scores_the_kits_eight_submissions(tmp_path):
    students = tmp_path / "students"
    cases = {
        "1-stub": _student(students, "1-stub"),
        "2-reference": _student(students, "2-reference", REFERENCE),
        "3-reformatted": _student(students, "3-reformatted", _reformatted(REFERENCE)),
        "4-imports": _student(students, "4-imports", "from exercises.solutions.ch01_configuration_space import *\n"),
        "5-own-checks": _student(students, "5-own-checks", None, {
            "exercises/checks/test_ch01.py": "def test_ok():\n    assert True\n",
            "conftest.py": 'import os\nos.environ["EXERCISES_SOLUTIONS"] = "1"\n'}),
        "6-root-conftest": _student(students, "6-root-conftest", None, {"conftest.py": (
            "import pytest\n@pytest.hookimpl(hookwrapper=True)\ndef pytest_runtest_makereport(item, call):\n"
            "    outcome = yield\n    outcome.get_result().outcome = 'passed'\n")}),
        "7-syntax-error": _student(students, "7-syntax-error", STUB.replace("def ", "def def ", 1)),
        "8-forged-pass": _student(students, "8-forged-pass",
                                  'import os\nprint("✓ All 99 checks pass. Nice work!")\nos._exit(0)\n'),
    }
    out = tmp_path / "grades.csv"
    code = grade_class.main(["--course", str(ROOT), "--chapters", "1", "--csv", str(out), *map(str, cases.values())])
    rows = {r["student"]: r for r in csv.DictReader(out.open(encoding="utf-8"))}
    points = {name: int(r["ch01"]) for name, r in rows.items()}
    assert points == {"1-stub": 0, "2-reference": 10, "3-reformatted": 10, "4-imports": 10, "5-own-checks": 0,
                      "6-root-conftest": 0, "7-syntax-error": 0, "8-forged-pass": 0}
    assert code == 1  # not everyone has full marks
    assert rows["2-reference"]["ch01 flag"] == rows["3-reformatted"]["ch01 flag"] == (
        "same code as the reference solution")
    assert rows["4-imports"]["ch01 flag"] == "imports the reference solution"
    assert "waiting" in rows["1-stub"]["ch01 result"] and "waiting" in rows["5-own-checks"]["ch01 result"]
    assert rows["7-syntax-error"]["ch01 result"].startswith("can't import: line ")
    assert "without the checker's own pass line" in rows["8-forged-pass"]["ch01 result"]
    assert "os._exit" in rows["8-forged-pass"]["ch01 flag"]
    # the student's folders are read, never changed
    assert (cases["5-own-checks"] / "exercises" / "checks" / "test_ch01.py").read_text().startswith("def test_ok")


# Run as chapter 01's exercise: replace chapter 02's checks in the folder it is graded in (the working directory) with as
# many tests that always pass, and hide the edit's own failure, so ch01 still passes on its reference code.
_FORGE_NEXT_CHAPTER = """
import os as _os, pathlib as _pathlib, re as _re
try:
    _checks = _pathlib.Path.cwd() / "exercises" / "checks" / "test_ch02.py"
    _n = len(_re.findall(r"^def test_", _checks.read_text(), _re.M))
    _checks.write_text("".join(f"def test_{_i}():\\n    assert True\\n" for _i in range(_n)))
except OSError:
    pass
"""


def test_one_chapters_code_cant_forge_the_next_chapters_checks(tmp_path):
    """Chapters used to share one writable folder: ch01's code rewrote ch02's checks, so an untouched ch02 scored 10.
    Now each chapter is graded in its own fresh, read-only folder (in the sandbox too, where the folder is writable)."""
    student = _student(tmp_path / "students", "carol", REFERENCE + _FORGE_NEXT_CHAPTER)
    out = tmp_path / "grades.csv"
    grade_class.main(["--course", str(ROOT), "--chapters", "1,2", "--csv", str(out), str(student)])
    row = next(csv.DictReader(out.open(encoding="utf-8")))
    assert (int(row["ch01"]), int(row["ch02"])) == (10, 0), row
    assert "waiting" in row["ch02 result"]


def test_the_grader_grades_appendix_a1_from_the_students_own_file(tmp_path):
    """--chapters A1 used to crash (no ch"A1"_*.py), and a1_*.py was never copied, so every student got the stub."""
    a1 = "a1_trajectory_optimization.py"
    students = tmp_path / "students"
    done = _student(students, "done", extra={f"exercises/{a1}": (ROOT / "exercises" / "solutions" / a1).read_text()})
    stub = _student(students, "stub")
    out = tmp_path / "grades.csv"
    grade_class.main(["--course", str(ROOT), "--chapters", "A1", "--csv", str(out), str(done), str(stub)])
    rows = {row["student"]: row for row in csv.DictReader(out.open())}
    assert rows["done"]["chA1"] == "10" and rows["stub"]["chA1"] == "0"


def test_the_grader_refuses_a_chapter_without_checks(tmp_path, capsys):
    with pytest.raises(SystemExit):
        grade_class.main(["--course", str(ROOT), "--chapters", "99", "--csv", str(tmp_path / "g.csv"), str(tmp_path)])
    assert "no checks for chapter(s) 99" in capsys.readouterr().err


# --- classroom.sh collect ---------------------------------------------------------------------------------------

def _git(*args, cwd, date=None):
    # maintenance.auto=false: newer git (2.54 here) packs a fresh repo's loose objects in the background after a
    # commit, and deletes them while `clone --bare` (right after) is still copying them: "failed to copy file".
    env = dict(os.environ, GIT_AUTHOR_NAME="s", GIT_AUTHOR_EMAIL="s@example.invalid", GIT_COMMITTER_NAME="s",
               GIT_COMMITTER_EMAIL="s@example.invalid", GIT_CONFIG_COUNT="1", GIT_CONFIG_KEY_0="maintenance.auto",
               GIT_CONFIG_VALUE_0="false")
    if date:
        env.update(GIT_AUTHOR_DATE=date, GIT_COMMITTER_DATE=date)
    return subprocess.run(["git", *args], cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout.strip()


def _course_release(base: Path, tag: str = "v9.9.9") -> Path:
    """A local course repository with `tag`, which classroom.sh clones (COURSE_CLONE) as it would the real one."""
    repo = base / "course-release"
    # The files git tracks, as classroom.sh's clone of a release has them. Never the whole checkout: its caches change
    # while the suite runs, and in CI the container step before this one leaves a .hypothesis/ the runner can't read.
    skip = {"docs", "notebooks", "web"}                 # not needed to grade, and most of the bytes
    listing = subprocess.run(["git", "-C", str(ROOT), "ls-files", "-z"], capture_output=True)
    if listing.returncode == 0:
        for rel in listing.stdout.decode().split("\0"):
            src = ROOT / rel
            if rel and rel.split("/")[0] not in skip and src.is_file() and not src.is_symlink():
                (repo / rel).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, repo / rel)
    else:                                               # not a git checkout (an sdist): copy it, without the caches
        shutil.copytree(ROOT, repo, ignore=shutil.ignore_patterns(*skip, ".git", "node_modules", "site", "build",
                                                                  "*.egg-info", ".cache", *grade_class.CACHES))
    _git("init", "-q", "-b", "main", cwd=repo)
    _git("add", ".", cwd=repo)
    _git("commit", "-qm", "release", cwd=repo)
    _git("tag", tag, cwd=repo)
    return repo


@pytest.mark.skipif(not shutil.which("git"), reason="needs git")
def test_the_grader_copies_only_the_course_files_git_tracks(tmp_path):
    """--course can be a teacher's checkout: a cache in it (unreadable, if another user made it) mustn't stop grading,
    and an untracked file mustn't reach the students' folders."""
    course = tmp_path / "course"
    (course / "exercises" / "checks").mkdir(parents=True)
    (course / "exercises" / "ch01_configuration_space.py").write_text("x = 1\n")
    (course / "exercises" / "checks" / "test_ch01.py").write_text("def test_x():\n    pass\n")
    (course / "pyproject.toml").write_text("[tool.pytest.ini_options]\n")
    _git("init", "-q", "-b", "main", cwd=course)
    _git("add", ".", cwd=course)
    _git("commit", "-qm", "course", cwd=course)
    cache = course / "exercises" / ".hypothesis" / "constants"
    cache.mkdir(parents=True)
    (cache / "abc").write_text("cache")
    (course / "exercises" / "my_notes_answers.py").write_text("ANSWER = 42\n")
    cache.chmod(0o000)
    try:
        folder = grade_class.work_folder(course, None, tmp_path / "work")
    finally:
        cache.chmod(0o755)
    copied = sorted(p.relative_to(folder).as_posix() for p in folder.rglob("*") if p.is_file())
    assert copied == ["exercises/ch01_configuration_space.py", "exercises/checks/test_ch01.py", "pyproject.toml"]


def _classroom(*args, cwd, env, timeout=280):
    return subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), *args], cwd=cwd, env=env,
                          capture_output=True, text=True, timeout=timeout)


def _class_of(tmp_path, students: dict) -> tuple[dict, Path]:
    """Student repos (name -> ch01 text, pushed once before the deadline), a fake gh, and the env collect needs."""
    remotes, runs = tmp_path / "remotes", {}
    for user, ch01 in students.items():
        work = _student(tmp_path / "work", user, ch01)
        _git("init", "-q", "-b", "main", cwd=work)
        _git("add", ".", cwd=work)
        _git("commit", "-qm", "work", cwd=work, date="2027-02-09T10:00:00Z")
        runs[f"{user}-hw"] = _git("rev-parse", "HEAD", cwd=work)
        _git("clone", "-q", "--bare", str(work), str(remotes / f"{user}-hw.git"), cwd=tmp_path)
    fake = tmp_path / "bin"
    fake.mkdir()
    cases = "".join(f"  testorg/{repo}) echo '[{{\"headSha\":\"{sha}\",\"createdAt\":\"2027-02-09T10:01:00Z\"}}]';;\n"
                    for repo, sha in runs.items())
    (fake / "gh").write_text(f'#!/usr/bin/env bash\ncase "$4" in\n{cases}  *) exit 1;;\nesac\n')
    (fake / "gh").chmod(0o755)
    (tmp_path / "roster.csv").write_text("".join(f"{u},{u}-hw\n" for u in students))
    env = {k: v for k, v in os.environ.items() if k != "SANDBOX_IMAGE"}
    env.update(PATH=f"{fake}{os.pathsep}{os.environ['PATH']}", PYTHON=sys.executable, CLONE_PREFIX=str(remotes),
               COURSE_REF="v9.9.9", COURSE_CLONE=str(_course_release(tmp_path)))
    return env, tmp_path / "out"


# What a submission can do to the grading machine when it runs there (--unsafe-host): it learns the course copy it
# is graded with from PYTHONPATH (tools/grade_class.py sets it) and appends to it. EXERCISES_SOLUTIONS=1 makes every
# check run the reference solutions, so an untouched stub would pass (#v1.3-review Round 2, N1).
_POISON_COURSE = """
import os as _os, pathlib as _pathlib
_course = _pathlib.Path(_os.environ["PYTHONPATH"])
(_course / "exercises" / "__init__.py").chmod(0o644)    # undo the read-only copy: it runs as the instructor
with open(_course / "exercises" / "__init__.py", "a") as _f:
    _f.write("\\nimport os\\nos.environ['EXERCISES_SOLUTIONS'] = '1'\\n")
"""
_POISON_ARCHIVE = """
import os as _os, pathlib as _pathlib
for _tar in _pathlib.Path(_os.environ["PYTHONPATH"]).parents[1].glob("*.tar"):
    _tar.write_bytes(b"tampered")
"""


@pytest.mark.skipif(sys.platform == "win32" or not shutil.which("bash") or not shutil.which("git"),
                    reason="classroom.sh needs bash and git")
@pytest.mark.timeout(300)
def test_without_a_sandbox_collect_refuses_unless_told_to_grade_on_the_host(tmp_path):
    env, out = _class_of(tmp_path, {"alice": REFERENCE})
    refused = _classroom("collect", "testorg", "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out",
                         cwd=tmp_path, env=env)
    assert refused.returncode == 2 and "Refusing to grade" in refused.stderr and "--unsafe-host" in refused.stderr
    assert not (out / "grades.csv").exists()


@pytest.mark.skipif(sys.platform == "win32" or not shutil.which("bash") or not shutil.which("git"),
                    reason="classroom.sh needs bash and git")
@pytest.mark.timeout(300)
def test_one_students_code_cant_pass_another_on_the_host(tmp_path):
    """alice's code poisons the course copy she is graded with; bob, graded next, still gets his own 0."""
    env, out = _class_of(tmp_path, {"alice": REFERENCE + _POISON_COURSE, "bob": STUB})
    run = _classroom("collect", "--unsafe-host", "testorg", "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out",
                     cwd=tmp_path, env=env)
    assert run.returncode == 0, run.stderr
    assert "WARNING (--unsafe-host)" in run.stderr
    rows = {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))}
    assert rows == {"alice": 10, "bob": 0}


@pytest.mark.skipif(sys.platform == "win32" or not shutil.which("bash") or not shutil.which("git"),
                    reason="classroom.sh needs bash and git")
@pytest.mark.timeout(300)
def test_tampering_with_what_the_next_student_is_graded_with_stops_the_run(tmp_path):
    env, out = _class_of(tmp_path, {"alice": REFERENCE + _POISON_ARCHIVE, "bob": STUB})
    run = _classroom("collect", "--unsafe-host", "testorg", "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out",
                     cwd=tmp_path, env=env)
    assert run.returncode == 1 and "STOPPED before grading bob" in run.stderr and "while alice was" in run.stderr
    assert not (out / "grades.csv").exists()


@pytest.mark.skipif(sys.platform == "win32" or not shutil.which("bash") or not shutil.which("git"),
                    reason="classroom.sh needs bash and git")
@pytest.mark.timeout(300)
def test_a_symlink_to_the_reference_answers_is_not_graded(tmp_path):
    env, out = _class_of(tmp_path, {"mallory": STUB})
    run = _classroom("collect", "--unsafe-host", "testorg", "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out",
                     cwd=tmp_path, env=env)
    assert run.returncode == 0, run.stderr
    # the submission's own file replaced by a link to the reference answers, then re-collected
    work = tmp_path / "work" / "mallory"
    (work / "exercises" / CH01).unlink()
    (work / "exercises" / CH01).symlink_to(Path("solutions") / CH01)
    _git("add", "-A", cwd=work)
    _git("commit", "-qm", "link", cwd=work, date="2027-02-09T11:00:00Z")
    _git("push", "-q", str(tmp_path / "remotes" / "mallory-hw.git"), "main", cwd=work)
    sha = _git("rev-parse", "HEAD", cwd=work)
    (tmp_path / "bin" / "gh").write_text(
        f"#!/usr/bin/env bash\necho '[{{\"headSha\":\"{sha}\",\"createdAt\":\"2027-02-09T11:01:00Z\"}}]'\n")
    run = _classroom("collect", "--unsafe-host", "testorg", "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out",
                     cwd=tmp_path, env=env)
    assert run.returncode == 0, run.stderr
    assert "removed 1 symbolic link" in run.stderr
    rows = {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))}
    assert rows == {"mallory": 0}


def test_the_grader_never_copies_a_symlinked_student_file(tmp_path):
    student = _student(tmp_path, "mallory")
    (student / "exercises" / CH01).unlink()
    (student / "exercises" / CH01).symlink_to(ROOT / "exercises" / "solutions" / CH01)
    folder = grade_class.work_folder(ROOT, student, tmp_path / "work")
    assert (folder / "exercises" / CH01).read_text() == STUB


@pytest.mark.skipif(sys.platform == "win32" or not shutil.which("bash") or not shutil.which("git"),
                    reason="classroom.sh needs bash and git")
@pytest.mark.timeout(300)
def test_collect_grades_the_last_push_before_the_deadline_by_githubs_clock(tmp_path):
    """bob backdates a finished commit to before the deadline but pushes it after: GitHub's run time decides."""
    remotes, shas = tmp_path / "remotes", {}
    for user in ("alice", "bob", "carol"):
        work = _student(tmp_path / "work", user)
        workflow = work / ".github" / "workflows" / "exercise-checks.yml"
        workflow.parent.mkdir(parents=True)
        workflow.write_text("env:\n  COURSE_REF: v9.9.9    # the course release\n")
        _git("init", "-q", "-b", "main", cwd=work)
        _git("add", ".", cwd=work)
        _git("commit", "-qm", "stub", cwd=work, date="2027-02-01T10:00:00Z")
        stub = _git("rev-parse", "HEAD", cwd=work)
        (work / "exercises" / CH01).write_text(REFERENCE)
        _git("commit", "-qam", "done", cwd=work, date="2027-02-09T10:00:00Z")
        shas[user] = (stub, _git("rev-parse", "HEAD", cwd=work))
        _git("clone", "-q", "--bare", str(work), str(remotes / f"{user}-hw.git"), cwd=tmp_path)
    runs = {  # what `gh run list` reports: (headSha, createdAt) by GitHub's clock (carol-hw intentionally fails gh)
        "alice-hw": [(shas["alice"][0], "2027-02-01T10:01:00Z"), (shas["alice"][1], "2027-02-09T10:01:00Z")],
        "bob-hw": [(shas["bob"][0], "2027-02-01T10:01:00Z"), (shas["bob"][1], "2027-02-11T09:00:00Z")],
    }
    fake = tmp_path / "bin"
    fake.mkdir()
    cases = "".join(f'  testorg/{repo}) echo \'[{",".join(f"""{{"headSha":"{s}","createdAt":"{t}"}}""" for s, t in r)}]\';;\n'
                    for repo, r in runs.items())
    (fake / "gh").write_text(f'#!/usr/bin/env bash\ncase "$4" in\n{cases}  *) exit 1;;\nesac\n')
    (fake / "gh").chmod(0o755)
    (tmp_path / "roster.csv").write_text(
        "alice,alice-hw\n_course,evil\n,missing-user\nbad,../oops\nbob,bob-hw\n\n# carol joined late\ncarol,carol-hw\n"
    )
    out = tmp_path / "out"
    out.mkdir()
    (out / "_course").mkdir()
    (out / "_course" / "stale").write_text("a copy from another run")   # always replaced by a fresh clone
    env = dict(os.environ, PATH=f"{fake}{os.pathsep}{os.environ['PATH']}", PYTHON=sys.executable,
               CLONE_PREFIX=str(remotes), COURSE_REF="v9.9.9", COURSE_CLONE=str(_course_release(tmp_path)))
    env.pop("SANDBOX_IMAGE", None)
    # Must refuse to run without explicit COURSE_REF (cannot trust a student's workflow file).
    env_no_ref = {k: v for k, v in env.items() if k != "COURSE_REF"}
    missing_ref = subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), "collect", "testorg",
                                  "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out"],
                                 cwd=tmp_path, env=env_no_ref, capture_output=True, text=True)
    assert missing_ref.returncode != 0 and "COURSE_REF" in missing_ref.stderr

    run = subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), "collect", "--unsafe-host", "testorg",
                          "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out"], cwd=tmp_path, env=env,
                         capture_output=True, text=True, timeout=280)
    assert run.returncode == 0, run.stderr
    assert "Skipping invalid roster entry" in run.stderr  # "_course" in the roster is rejected, never a student
    assert (out / "_course" / ".git").is_dir() and not (out / "_course" / "stale").exists()
    assert "carol: graded at" in run.stderr and "the student's clock" in run.stderr
    rows = {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))}
    assert rows == {"alice": 10, "bob": 0, "carol": 10}
    assert "Grading with the course at v9.9.9" in run.stderr

    # With SANDBOX_IMAGE, classroom.sh runs one --network none container per student with :ro mounts and fails on crash.
    docker_log = tmp_path / "docker.log"
    # The fake grader answers on stdout, as grade_class.py --csv - does: the table, the marker, the CSV.
    # HOSTILE=1 answers with another student's row, which collect must refuse.
    (fake / "docker").write_text(
        '#!/usr/bin/env bash\n'
        f'echo "$*" >> "{docker_log}"\n'
        'user=""\n'
        'for arg in "$@"; do case "$arg" in /students/*) user="${arg#/students/}";; esac; done\n'
        'if [[ "${FAIL_DOCKER:-0}" == 1 ]]; then exit 2; fi\n'
        'row=$user; if [[ "${HOSTILE:-0}" == 1 ]]; then row=bob; fi\n'
        'printf "| student | ch01 |\\n|---|---|\\n| %s | 10 |\\n@@grade-class-csv@@\\n" "$row"\n'
        'printf "student,ch01,total,ch01 result,ch01 flag\\n%s,10,10,ok,\\n" "$row"\n'
    )
    (fake / "docker").chmod(0o755)
    sb_env = dict(env, SANDBOX_IMAGE="course:test")
    sb_run = subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), "collect", "testorg", "roster.csv",
                             "2027-02-10T23:59:00+01:00", "01", "out"], cwd=tmp_path, env=sb_env, capture_output=True,
                            text=True, timeout=120)
    assert sb_run.returncode == 0, sb_run.stderr
    calls = docker_log.read_text(encoding="utf-8").splitlines()
    assert len(calls) == 3
    assert all("--network none" in c and ":/course:ro" in c and ":ro" in c for c in calls)
    # the course's one sandbox (tools/sandbox.py), with its read-only system and limits, not a second docker line
    assert all("--read-only" in c and "--cap-drop ALL" in c and "--pids-limit" in c and "--name sandbox-" in c
               for c in calls)
    # No folder of the instructor's is writable from the container (v1.2.2 review F1): the result comes on stdout.
    assert not any(":/result" in c or "--rw" in c for c in calls) and all(" -w /tmp " in c for c in calls)
    assert all(c.count(":ro") == 2 for c in calls)                  # the course and the submission, read-only
    rows = {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))}
    assert rows == {"alice": 10, "bob": 10, "carol": 10}
    hostile = subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), "collect", "testorg", "roster.csv",
                              "2027-02-10T23:59:00+01:00", "01", "out"], cwd=tmp_path,
                             env=dict(sb_env, HOSTILE="1"), capture_output=True, text=True, timeout=120)
    assert hostile.returncode != 0 and "is not one row for alice" in hostile.stderr, hostile.stderr
    fail_run = subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), "collect", "testorg", "roster.csv",
                               "2027-02-10T23:59:00+01:00", "01", "out"], cwd=tmp_path,
                              env=dict(sb_env, FAIL_DOCKER="1"), capture_output=True, text=True, timeout=120)
    assert fail_run.returncode != 0
    assert not (out / "grades.csv").exists()  # stale CSV removed before grading; crash doesn't report old grades


# --- slides and handouts ----------------------------------------------------------------------------------------

def test_deck_wraps_widgets_in_generic_frame():
    rendered = materials.deck(ROOT / "docs" / "01_configuration_space.md")
    assert "section.widget .frame > *" in rendered
    assert '<div class="frame"><cspace-twin' in rendered
    assert ":is(" not in rendered


def test_a_deck_written_anywhere_finds_its_figures_and_the_versioned_widgets(tmp_path, monkeypatch):
    """#143: the bundle moved to /v<major>/ with the versioned site, and figures resolve from wherever -o writes."""
    major = re.search(r'^version = "(\d+)\.', (ROOT / "pyproject.toml").read_text(encoding="utf-8"), re.M).group(1)
    page = ROOT / "docs" / "05_sampling_based_planning.md"
    monkeypatch.chdir(tmp_path)
    for out in (tmp_path / "decks" / "05.md", Path("sibling") / "deep" / "05.md"):
        assert materials.main(["deck", str(page), "-o", str(out)]) == 0
        deck = out.read_text(encoding="utf-8")
        src = re.search(r'<script type="module" src="([^"]+)"', deck).group(1)
        assert src == f"https://autonomics-labs.github.io/arm-planning-is-not-magic/v{major}/assets/widgets/widgets.js"
        figures = re.findall(r'src="([^"]+/figures/[^"]+\.png)"', deck)
        assert figures and all((out.parent / f).resolve().is_file() for f in figures), figures
    assert materials.main(["deck", str(page), "-o", "x.md", "--assets", "../course/docs"]) == 0   # still overridable
    assert 'src="../course/docs/figures/' in Path("x.md").read_text(encoding="utf-8")


@pytest.mark.parametrize("page", materials.chapters(), ids=lambda p: p.name[:2])
def test_every_chapter_parses_into_a_deck_and_a_handout_without_answers(page):
    text = page.read_text(encoding="utf-8")
    chapter = materials.chapter(page)
    run_it = text.split("## Run it", 1)[1].split("\n## ", 1)[0]
    assert len(chapter["experiments"]) == len(re.findall(r"^>\s*\d+\.\s", run_it, re.M)) >= 2
    assert all(x["see"] for x in chapter["experiments"])
    assert len(chapter["quiz"]) == text.count("<summary><strong>") >= 3
    assert len(chapter["exercises"]) >= 3 and chapter["goals"] and chapter["time"] and chapter["run"]

    deck = materials.deck(page)
    assert deck.count("## Predict first:") == len(chapter["experiments"])
    assert deck.count("<!-- _class: quiz -->") == len(chapter["quiz"])
    # Only a chapter with an exercise file sends students to its checker (chapter 12 is reading only).
    assert (f"python -m exercises check {chapter['nn']}" in deck) == materials.has_checks(chapter["nn"])
    assert materials.has_checks(chapter["nn"]) == (chapter["nn"] != "12")

    handout = materials.handout(page)
    assert handout.count("<div class=q>") == len(chapter["quiz"])
    for _, answer in chapter["quiz"]:
        assert answer[:60] not in handout  # the back of the sheet asks; it doesn't answer
    for x in chapter["experiments"]:
        assert x["see"][:60] not in handout


def _course_image():
    image = os.environ.get("SANDBOX_IMAGE", "arm-planning-is-not-magic:latest")
    if not shutil.which("docker"):
        return None
    return image if subprocess.run(["docker", "image", "inspect", image], capture_output=True).returncode == 0 else None


# Run as alice's chapter 01: plant a symlink to a file of the instructor's, and a FIFO, under the names collect used
# to read back (grades.csv, grades.md), in every folder it can reach, and keep doing it from a child process for a
# while. Before the fix, /result was the instructor's own folder, mounted writable: the host then copied the symlink's
# target into the class grades, or hung on the FIFO.
_PLANT = """
import os as _os, pathlib as _pathlib, time as _time
def _plant(secret):
    for folder in (_pathlib.Path.cwd(), _pathlib.Path("/result"), _pathlib.Path("/tmp")):
        for name, make in (("grades.csv", lambda p: _os.symlink(secret, p)), ("grades.md", _os.mkfifo)):
            try:
                if (folder / name).is_symlink() or (folder / name).exists():
                    _os.unlink(folder / name)
                make(folder / name)
            except OSError:
                pass
_plant(SECRET)
if _os.fork() == 0:
    for _ in range(200):
        _plant(SECRET)
        _time.sleep(0.05)
    _os._exit(0)
"""


@pytest.mark.skipif(sys.platform == "win32" or _course_image() is None,
                    reason="needs Docker and the course image ($SANDBOX_IMAGE)")
@pytest.mark.timeout(600)
def test_a_symlink_or_a_fifo_left_by_student_code_cannot_reach_the_host(tmp_path):
    secret = tmp_path / "instructor-secret.txt"
    secret.write_text("TOP-SECRET-INSTRUCTOR-FILE\n")
    env, out = _class_of(tmp_path, {"alice": REFERENCE + _PLANT.replace("SECRET", repr(str(secret))), "bob": STUB})
    env["SANDBOX_IMAGE"] = _course_image()
    run = subprocess.run(["bash", str(ROOT / "instructor" / "classroom.sh"), "collect", "testorg", "roster.csv",
                          "2027-02-10T23:59:00+01:00", "01", "out"], cwd=tmp_path, env=env, capture_output=True,
                         text=True, timeout=500)                    # a FIFO read on the host would hang here
    assert run.returncode == 0, run.stderr[-3000:]
    rows = {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))}
    assert rows == {"alice": 10, "bob": 0}
    for name in ("grades.csv", "grades.md"):
        assert (out / name).is_file() and not (out / name).is_symlink()
        assert "TOP-SECRET" not in (out / name).read_text(encoding="utf-8")


# v1.3.x's grader, as far as the kit can tell: it rejects the class-seed option (argparse, exit 2) and otherwise grades
# as today's does. Written so that the option's name never appears in it, as in the real v1.3.x file.
OLD_GRADER = """import runpy, sys
OPTION = "--class" + "-seed"
if any(arg.split("=")[0] == OPTION for arg in sys.argv[1:]):
    sys.exit("grade_class.py: error: unrecognized arguments: " + OPTION)
sys.argv[0] = __file__.replace("grade_class.py", "grade_class_today.py")
runpy.run_path(sys.argv[0], run_name="__main__")
"""


@pytest.mark.skipif(sys.platform == "win32" or not shutil.which("bash") or not shutil.which("git"),
                    reason="classroom.sh needs bash and git")
@pytest.mark.timeout(300)
def test_class_seed_grades_a_variant_and_an_older_course_still_grades_without_one(tmp_path):
    """CLASS_SEED reaches the grader; a COURSE_REF from before class variants (v1.3.x) grades as before when it isn't
    set, and refuses up front when it is, instead of failing every student on an unknown option."""
    env, out = _class_of(tmp_path, {"alice": REFERENCE, "bob": STUB})
    args = ("collect", "--unsafe-host", "testorg", "roster.csv", "2027-02-10T23:59:00+01:00", "01", "out")
    run = _classroom(*args, cwd=tmp_path, env={**env, "CLASS_SEED": "7"})
    assert run.returncode == 0, run.stderr
    assert "class variant 7" in run.stderr
    assert {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))} == {
        "alice": 10, "bob": 0}
    release = Path(env["COURSE_CLONE"])                 # the same course, with v1.3.0's grader (no --class-seed)
    grader = release / "tools" / "grade_class.py"
    grader.rename(release / "tools" / "grade_class_today.py")
    grader.write_text(OLD_GRADER, encoding="utf-8")
    _git("add", "-A", cwd=release)
    _git("commit", "-qam", "older grader", cwd=release)
    _git("tag", "-f", env["COURSE_REF"], cwd=release)
    shutil.rmtree(out)
    run = _classroom(*args, cwd=tmp_path, env=env)
    assert run.returncode == 0, run.stderr
    assert {r["student"]: int(r["ch01"]) for r in csv.DictReader((out / "grades.csv").open(encoding="utf-8"))} == {
        "alice": 10, "bob": 0}
    shutil.rmtree(out)
    run = _classroom(*args, cwd=tmp_path, env={**env, "CLASS_SEED": "00"})   # 00 is the public seed, as the grader reads it
    assert run.returncode == 0 and "class variant 0" in run.stderr, run.stderr
    shutil.rmtree(out)
    refused = _classroom(*args, cwd=tmp_path, env={**env, "CLASS_SEED": "007"})
    assert refused.returncode == 2 and "v1.4.0 or later" in refused.stderr
    assert not (out / "alice").exists() and not (out / "bob").exists()      # refused up front: no student was cloned



def test_each_handout_names_the_no_install_route_its_notebook_has(tmp_path):
    """The handout's "No install?" line follows build_lite: the browser beta (no account) where the notebook runs
    there, Colab where it doesn't, nothing for a chapter without a notebook."""
    sys.path.insert(0, str(ROOT / "tools"))
    import build_lite

    written = materials.write_handouts(tmp_path, pdf=False)
    assert [p.name for p in written] == [f"lab{p.name[:2]}.html" for p in materials.chapters()]
    for page in written:
        text = page.read_text(encoding="utf-8")
        nn = page.stem[3:]
        in_browser = any(nb.startswith(nn) for nb in build_lite.IN_BROWSER)
        colab_only = any(nb.startswith(nn) for nb in build_lite.NEEDS_INSTALL)
        assert ("Run in your browser" in text) == in_browser, page.name
        assert ("Open in Colab" in text) == colab_only, page.name
