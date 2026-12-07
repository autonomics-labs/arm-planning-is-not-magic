"""python -m exercises list | check <NN|all> [--solutions] | challenge [--solutions]"""

import argparse
import importlib
import os
import re
import sys
from pathlib import Path

try:
    import pytest
except ImportError:  # the checks run on pytest; say how to get it instead of a traceback
    sys.exit('The exercise checks need pytest. Install it with:  pip install -e ".[all]"')

from exercises import CHAPTERS

HERE = Path(__file__).resolve().parent


_MISSING = re.compile(r"module 'exercises\.(?:solutions\.)?\w+' has no attribute '(\w+)'")


class _Tally:
    """Collects pass / fail / not-started counts from a pytest run, plus import errors and missing functions."""

    def __init__(self):
        self.passed = self.failed = self.todo = 0
        self.import_errors = []     # pytest's report text for each module that failed to import
        self.missing = set()        # functions a check asked for that the exercise file doesn't define

    def pytest_collectreport(self, report):
        if report.failed:           # a check module imports the exercise file, so a SyntaxError lands here
            self.import_errors.append(str(report.longrepr))

    def pytest_runtest_logreport(self, report):
        if report.when == "call" or report.skipped:
            if report.passed:
                self.passed += 1
            elif report.skipped:
                self.todo += 1
            else:
                self.failed += 1
                self.missing.update(_MISSING.findall(str(report.longrepr)))


def _where(error_text, module):
    """'line N: <error>' for the first place the traceback points into the exercise file, else the error alone."""
    lines = [line.strip() for line in error_text.splitlines()]
    message = next((line[1:].strip() for line in reversed(lines) if line.startswith("E ")), "")
    for line in lines:
        # traceback frames look like `exercises/chNN_x.py:12: in <module>`; syntax errors like `File "...", line 12`
        found = re.search(rf'{module}\.py(?::(\d+):|", line (\d+))', line)
        if found:
            return f"line {found.group(1) or found.group(2)}: {message}"
    return message


def check(chapters) -> int:
    all_good = True
    for chapter in chapters:
        tally = _Tally()
        module = CHAPTERS[chapter]
        print(f"\n=== Chapter {chapter}: exercises/{module}.py ===")
        test_file = HERE / "checks" / f"test_ch{chapter}.py"
        code = pytest.main([str(test_file), "-q", "--no-header", "-p", "no:cacheprovider",
                            "--tb=line", "-rN"], plugins=[tally])
        ran = tally.passed + tally.failed + tally.todo
        if tally.import_errors:
            print(f"✗ exercises/{module}.py could not be imported, so none of its checks ran.")
            print(f"  {_where(tally.import_errors[0], module)}")
            print("  Fix that (the full traceback is above) and run again.")
        elif ran == 0 or code not in (pytest.ExitCode.OK, pytest.ExitCode.TESTS_FAILED):
            print(f"✗ No checks ran for chapter {chapter} (pytest exit code {int(code)}). "
                  "Please report this as a bug.")
        elif tally.failed:
            for name in sorted(tally.missing):
                print(f"✗ exercises/{module}.py has no function {name}(). Did you rename or delete it?")
            print(f"✗ {tally.failed} check(s) failing. Read the hints above, fix, and run again.")
        elif tally.todo:
            print(f"… {tally.todo} check(s) waiting: replace the NotImplementedError lines to start.")
        else:
            print(f"✓ All {tally.passed} checks pass. Nice work!")
        ok = not tally.import_errors and ran > 0 and not tally.failed and not tally.todo
        all_good = all_good and ok and code in (pytest.ExitCode.OK, pytest.ExitCode.TESTS_FAILED)
    return 0 if all_good else 1


def challenge() -> int:
    from exercises import challenges, load

    entries = load("my_challenges")
    reference = importlib.import_module("exercises.solutions.my_challenges")

    print("Scoring planning challenges (UR5 around demo 00's three obstacles)...")
    yours = challenges.score_planner(entries.plan)
    par = challenges.score_planner(reference.plan)
    print("Scoring the timing challenge (12-waypoint path, v_max = 1 rad/s, a_max = 2 rad/s^2)...")
    yours_t = challenges.score_timing(entries.time_path)
    par_t = challenges.score_timing(reference.time_path)

    def cell(problem, value, fmt):
        return "invalid" if problem else fmt.format(value)

    rows = [
        ("fewest-checks", "collision checks", cell(yours[0], yours[1], "{:d}"), cell(par[0], par[1], "{:d}")),
        ("shortest-path", "path length [rad]", cell(yours[0], yours[2], "{:.2f}"), cell(par[0], par[2], "{:.2f}")),
        ("fastest-trajectory", "duration [s]", cell(yours_t[0], yours_t[1], "{:.2f}"),
         cell(par_t[0], par_t[1], "{:.2f}")),
    ]
    print(f"\n{'challenge':20s} {'score (lower wins)':20s} {'you':>10s} {'par':>10s}")
    print("-" * 64)
    for row in rows:
        print(f"{row[0]:20s} {row[1]:20s} {row[2]:>10s} {row[3]:>10s}")
    for name, problem in [("planning", yours[0]), ("timing", yours_t[0])]:
        if problem:
            print(f"\nYour {name} entry was disqualified: {problem}")
    if par[0] or par_t[0]:
        print(f"\nThe reference entry is invalid ({par[0] or par_t[0]}): please report this as a bug.")
        return 1
    return 0 if not (yours[0] or yours_t[0]) else 1


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m exercises", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("list", help="list the exercises")
    check_cmd = sub.add_parser("check", help="check one chapter (e.g. 05) or all")
    check_cmd.add_argument("chapter", choices=[*CHAPTERS, "all"])
    challenge_cmd = sub.add_parser("challenge", help="score my_challenges.py against par")
    for cmd in (check_cmd, challenge_cmd):
        cmd.add_argument("--solutions", action="store_true",
                         help="use the reference solutions (what CI does)")
    args = parser.parse_args(argv)

    if getattr(args, "solutions", False):
        os.environ["EXERCISES_SOLUTIONS"] = "1"
    if args.command == "list":
        for chapter, module in CHAPTERS.items():
            print(f"  {chapter}  exercises/{module}.py")
        print("  --  exercises/my_challenges.py  (python -m exercises challenge)")
        return 0
    if args.command == "check":
        return check(list(CHAPTERS) if args.chapter == "all" else [args.chapter])
    return challenge()


if __name__ == "__main__":
    sys.exit(main())
