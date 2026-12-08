"""Grade a class's copies of the course with the course's own checker (no GitHub Classroom needed).

    python tools/grade_class.py --course <pinned course checkout> --chapters 01,02 [--points 10] STUDENT_DIR...

For each student checkout, and each chapter:
  1. builds a clean work folder from the pinned course: its `exercises/` package (checks, CLI, reference solutions)
     and its pytest settings, plus ONLY the student's `exercises/chNN_*.py` and `exercises/my_challenges.py`. Nothing
     else from the student's repo is used: a changed check, conftest.py, pytest setting or library file can't help;
  2. runs `python -m exercises check NN` there, in a fresh process, with a clean environment (no EXERCISES_SOLUTIONS)
     and a time limit. Full points = exit code 0 AND the checker's own "✓ All N checks pass" line with the N the
     reference solution gets; anything else is 0;
  3. flags, for a person to look at, a chapter file that imports the reference solution, matches it once comments,
     docstrings and layout are ignored, or reaches for the checker itself (exit calls, pytest, sys.modules, ...).
     A flag is a question to ask the student, not a penalty.
Prints a Markdown table (paste it anywhere; the class workflow adds it to the job summary) and writes a CSV.
Exit code 0 when every student has full marks, else 1 (so a student's own feedback run shows red until done).

Honest limit: student code runs in the same process as the checks, so a student who studies this grader can forge a
pass. That is why the teaching guide weights the auto-checked exercises at about 20 % and grades understanding
(predictions, written "why" answers, an oral check) for the rest. Run untrusted code in a container
(instructor/README.md, "Grade at the deadline").
"""

import argparse
import csv
import io
import os
import re
import shutil
import subprocess
import sys
import tempfile
import tokenize
from pathlib import Path

STUDENT_FILE = re.compile(r"ch\d\d_\w+\.py|a\d_\w+\.py|my_challenges\.py")   # chapters, appendix A1, challenges
RESULT_LINE = re.compile(r"^[✓✗…] ", re.M)
ALL_PASS = re.compile(r"^✓ All (\d+) checks pass", re.M)
IMPORTS_REFERENCE = re.compile(r"\bexercises\.solutions\b|from\s+\.solutions\b|\bsolutions\s+import\b")
# Things an exercise never needs and a forged pass would: leaving the process early, touching the test runner or the
# import system, or switching the checker to the reference solutions.
TOUCHES_CHECKER = re.compile(
    r"\b(?:os\._exit|sys\.exit|SystemExit|pytest|_pytest|sys\.modules|builtins|__import__|importlib|atexit|"
    r"EXERCISES_SOLUTIONS|EXERCISES_CLASS_SEED|class_seed|check_rng|_FROZEN_CLASS_SEED|exercises\.checks|conftest|"
    r"faulthandler|signal\.)\b|checks? pass"
)


def normalised(source: str):
    """Code tokens only (comments, docstrings and layout dropped), so reformatting doesn't hide a copy."""
    out, prev = [], None
    try:
        tokens = list(tokenize.generate_tokens(io.StringIO(source).readline))
    except (tokenize.TokenError, SyntaxError, IndentationError):
        return None  # doesn't even tokenise, so it isn't a copy
    layout = (tokenize.NL, tokenize.NEWLINE, tokenize.INDENT, tokenize.DEDENT)
    for tok in tokens:
        if tok.type == tokenize.COMMENT:
            continue
        if tok.type in layout:
            prev = tok.type
            continue
        if tok.type == tokenize.STRING and prev in (None, *layout):
            continue  # a bare string statement: a docstring
        out.append(tok.string)
        prev = tok.type
    return " ".join(out)


def _code_and_strings(source: str) -> str:
    """Source text with `#` comments removed, so comments don't trip text heuristics like `checks pass`."""
    try:
        tokens = list(tokenize.generate_tokens(io.StringIO(source).readline))
    except (tokenize.TokenError, SyntaxError, IndentationError):
        return source
    lines = source.splitlines(keepends=True)
    for tok in tokens:
        if tok.type == tokenize.COMMENT:
            row, col = tok.start
            newline = "\n" if lines[row - 1].endswith("\n") else ""
            lines[row - 1] = lines[row - 1][:col] + newline
    return "".join(lines)


def flags_for(text: str, reference: Path) -> str:
    found = []
    if IMPORTS_REFERENCE.search(text):
        found.append("imports the reference solution")
    elif reference.exists() and normalised(text) not in (None, "") and normalised(text) == normalised(
            reference.read_text(encoding="utf-8")):
        found.append("same code as the reference solution")
    touches = sorted({m.group(0) for m in TOUCHES_CHECKER.finditer(_code_and_strings(text))})
    if touches:
        found.append("reaches for the checker: " + ", ".join(touches))
    return "; ".join(found)


def course_exercise_files(course: Path) -> set[str]:
    """Canonical exercise module filenames from the pinned course checkout."""
    return {p.name for p in (course / "exercises").glob("*.py") if STUDENT_FILE.fullmatch(p.name)}


CACHES = ("__pycache__", ".pytest_cache", ".hypothesis", ".mypy_cache", ".ruff_cache")


def tracked_exercises(course: Path) -> list[str]:
    """The course's exercises/ files as git tracks them (paths relative to the course), or [] when the course isn't a
    git checkout (classroom.sh's copy is a `git archive`, which holds only those files anyway)."""
    try:
        listing = subprocess.run(["git", "-C", str(course), "ls-files", "-z", "--", "exercises"],
                                 capture_output=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired):
        return []
    return [rel for rel in listing.stdout.decode().split("\0") if rel] if listing.returncode == 0 else []


def work_folder(course: Path, student: Path | None, into: Path) -> Path:
    """A clean folder with the course's exercises package and pytest settings, plus the student's own files."""
    # Contents only, not permissions: the course copy may be read-only (classroom.sh), and the student's files go on
    # top of its stubs. The caller makes the finished folder read-only (read_only).
    # From a checkout (`--course path/to/course`), only the files git tracks: its caches (.hypothesis, .pytest_cache,
    # possibly another user's and unreadable) would stop the copy, and an untracked file of yours would reach every
    # student's folder.
    tracked = tracked_exercises(course)
    if tracked:
        for rel in tracked:
            src = course / rel
            if src.is_file() and not src.is_symlink():
                (into / rel).parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src, into / rel)
    else:
        shutil.copytree(course / "exercises", into / "exercises", ignore=shutil.ignore_patterns(*CACHES),
                        copy_function=shutil.copyfile)
    for folder in [into / "exercises", *(into / "exercises").rglob("*")]:
        if folder.is_dir():
            folder.chmod(0o755)
    shutil.copyfile(course / "pyproject.toml", into / "pyproject.toml")  # the course's pytest settings (time limit)
    if student is not None:
        expected = course_exercise_files(course)
        for name in expected:
            path = student / "exercises" / name
            if path.is_file() and not path.is_symlink():   # a link could point at the course's reference answers
                shutil.copy2(path, into / "exercises" / name)
    return into


def read_only(folder: Path) -> Path:
    """Take write permission away from everything in ``folder``. The code being graded runs as you, so this is a guard
    against plain writes (to the checks, or to the course it imports), not a sandbox: only SANDBOX_IMAGE is that."""
    for path in [*folder.rglob("*"), folder]:
        path.chmod(path.stat().st_mode & ~0o222)
    return folder


def _class_seed_arg(text: str) -> int:
    """A whole number >= 0, as exercises.parse_class_seed (this tool runs before the course is importable)."""
    if not text.isascii() or not text.isdigit():
        raise argparse.ArgumentTypeError(f"a class seed is a whole number >= 0, not {text!r}")
    return int(text)


def run_check(course: Path, folder: Path, chapter: str, timeout: int, solutions=False, class_seed=0):
    """(exit code or None on timeout, stdout) of `python -m exercises check NN` in folder."""
    env = {k: v for k, v in os.environ.items() if k not in ("EXERCISES_SOLUTIONS", "EXERCISES_CLASS_SEED", "PYTHONPATH", "PYTHONSTARTUP")}
    # The course's own packages (core, planners, ...) come from the pinned course, never from the student's repo.
    env.update(PYTHONPATH=str(course), PYTHONDONTWRITEBYTECODE="1", PYTHONNOUSERSITE="1", MPLBACKEND="Agg",
               EXERCISES_CLASS_SEED=str(class_seed))   # the class variant chosen at grading time (0: public)
    cmd = [sys.executable, "-m", "exercises", "check", chapter] + (["--solutions"] if solutions else [])
    try:
        run = subprocess.run(cmd, cwd=folder, env=env, capture_output=True, text=True, timeout=timeout,
                             encoding="utf-8", errors="replace")
        return run.returncode, run.stdout
    except subprocess.TimeoutExpired as err:
        out = err.stdout.decode(errors="replace") if isinstance(err.stdout, bytes) else (err.stdout or "")
        return None, out


def summary_of(stdout: str) -> str:
    """The checker's own verdict line, or the import error under it."""
    lines = stdout.splitlines()
    marks = [i for i, line in enumerate(lines) if RESULT_LINE.match(line)]
    if not marks:
        return "(no result line)"
    first = lines[marks[0]]
    if "could not be imported" in first and marks[0] + 1 < len(lines):
        return "can't import: " + lines[marks[0] + 1].strip()
    return first[2:]


def expected_counts(course: Path, chapters: list, timeout: int, class_seed: int = 0) -> dict:
    """How many checks the reference solution passes per chapter: the N a real pass must report."""
    counts = {}
    with tempfile.TemporaryDirectory(prefix="grade-reference-") as tmp:
        folder = work_folder(course, None, Path(tmp))
        for nn in chapters:
            code, out = run_check(course, folder, nn, timeout, solutions=True, class_seed=class_seed)
            found = ALL_PASS.search(out)
            if code != 0 or not found:
                raise SystemExit(f"The course's reference solution doesn't pass chapter {nn} in {course}:\n{out}")
            counts[nn] = int(found.group(1))
    return counts


def grade(course: Path, student: Path, chapters: list, points: int, timeout: int, counts: dict,
          class_seed: int = 0) -> dict:
    row = {"student": student.name}
    # Chapter "05" is ch05_*.py, appendix "A1" is a1_*.py (exercises/__init__.py's CHAPTERS).
    mine = {nn: next(iter(sorted((course / "exercises").glob(f"{'ch' + nn if nn.isdigit() else nn.lower()}_*.py"))))
            for nn in chapters}
    # Read every submitted file before any of the student's code runs: a running exercise could rewrite its own file.
    texts = {}
    for nn, ref in mine.items():
        path = student / "exercises" / ref.name
        texts[nn] = path.read_text(encoding="utf-8", errors="replace") if path.is_file() and not path.is_symlink() \
            else None
    for nn in chapters:
        # A fresh, read-only folder per chapter: code run for one chapter can't edit the checks of the next.
        with tempfile.TemporaryDirectory(prefix=f"grade-ch{nn}-") as tmp:
            folder = read_only(work_folder(course, student, Path(tmp)))
            code, out = run_check(course, folder, nn, timeout, class_seed=class_seed)
            found = ALL_PASS.search(out)
            ok = code == 0 and found is not None and int(found.group(1)) == counts[nn]
            if code is None:
                result = f"timed out after {timeout} s"
            elif code == 0 and not ok:
                result = "exit 0 without the checker's own pass line: look at this one"
            else:
                result = summary_of(out)
        text = texts[nn]
        row[f"ch{nn}"] = points if ok else 0
        row[f"ch{nn} result"] = result[:120] if text is not None else "no file (the course's stub was used)"
        row[f"ch{nn} flag"] = flags_for(text, course / "exercises" / "solutions" / mine[nn].name) if text else ""
    row["total"] = sum(row[f"ch{nn}"] for nn in chapters)
    return row


def table(rows: list, chapters: list, points: int) -> str:
    head = ["student", *[f"ch{nn}" for nn in chapters], "total", "result / flag"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in rows:
        notes = "; ".join(f"ch{nn}: {r[f'ch{nn} result']}" + (f" **[{r[f'ch{nn} flag']}]**" if r[f"ch{nn} flag"]
                                                                   else "") for nn in chapters)
        cells = [r["student"], *[str(r[f"ch{nn}"]) for nn in chapters], f"{r['total']}/{points * len(chapters)}",
                 notes.replace("|", "\\|")]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


# `--csv -`: the CSV goes to stdout after this line, below the table. instructor/classroom.sh grades that way, so no
# host folder is writable from the sandbox (v1.2.2 review F1: a result file the container could replace by a symlink
# or a FIFO made the host read any file, or hang). The host keeps what follows the last marker, and checks it.
CSV_MARKER = "@@grade-class-csv@@"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--course", type=Path, required=True, help="an untouched checkout of the course release")
    parser.add_argument("--chapters", required=True, help="comma-separated, e.g. 01,02")
    parser.add_argument("--points", type=int, default=10, help="points per chapter (default 10)")
    parser.add_argument("--timeout", type=int, default=600, help="seconds per chapter (default 600)")
    parser.add_argument("--class-seed", type=_class_seed_arg, default=0, metavar="N",
                        help="grade on this class variant of the checks' random inputs (default 0: the public one). "
                             "Pick it at grading time, as for the challenges' scene seeds")
    parser.add_argument("--csv", type=Path, default=Path("grades.csv"), help="where to write the CSV ('-': stdout)")
    parser.add_argument("students", type=Path, nargs="+", help="one checkout per student (folder name = student)")
    args = parser.parse_args(argv)
    course = args.course.resolve()
    chapters = [nn.strip().zfill(2) for nn in args.chapters.split(",") if nn.strip()]
    known = {p.stem[len("test_ch"):] for p in (course / "exercises" / "checks").glob("test_ch*.py")}
    unknown = [nn for nn in chapters if nn not in known]
    if unknown:
        parser.error(f"no checks for chapter(s) {', '.join(unknown)} in {course} (known: {', '.join(sorted(known))})")
    counts = expected_counts(course, chapters, args.timeout, args.class_seed)
    rows = [grade(course, s.resolve(), chapters, args.points, args.timeout, counts, args.class_seed)
            for s in args.students]
    text = io.StringIO()
    writer = csv.DictWriter(text, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    print(table(rows, chapters, args.points))
    if str(args.csv) == "-":
        print(CSV_MARKER)
        sys.stdout.write(text.getvalue())
    else:
        args.csv.write_text(text.getvalue(), encoding="utf-8", newline="")
    return 0 if all(r["total"] == args.points * len(chapters) for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
