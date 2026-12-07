"""python -m exercises list | check <NN|all> [--solutions] | challenge [--solutions]"""

import argparse
import importlib
import os
import sys
from pathlib import Path

import pytest

from exercises import CHAPTERS

HERE = Path(__file__).resolve().parent


class _Tally:
    """Collects pass / fail / not-started counts from a pytest run."""

    def __init__(self):
        self.passed = self.failed = self.todo = 0

    def pytest_runtest_logreport(self, report):
        if report.when == "call" or report.skipped:
            if report.passed:
                self.passed += 1
            elif report.skipped:
                self.todo += 1
            else:
                self.failed += 1


def check(chapters) -> int:
    all_good = True
    for chapter in chapters:
        tally = _Tally()
        print(f"\n=== Chapter {chapter}: exercises/{CHAPTERS[chapter]}.py ===")
        test_file = HERE / "checks" / f"test_ch{chapter}.py"
        pytest.main([str(test_file), "-q", "--no-header", "-p", "no:cacheprovider",
                     "--tb=line", "-rN"], plugins=[tally])
        if tally.failed:
            print(f"✗ {tally.failed} check(s) failing. Read the hints above, fix, and run again.")
        elif tally.todo:
            print(f"… {tally.todo} check(s) waiting: replace the NotImplementedError lines to start.")
        else:
            print(f"✓ All {tally.passed} checks pass. Nice work!")
        all_good = all_good and not tally.failed and not tally.todo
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
