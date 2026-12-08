"""python -m exercises list | check <NN|all> [--solutions] | challenge [--solutions] | capstone [--solutions]"""

import argparse
import codecs
import importlib
import os
import re
import sys
from collections import Counter
from pathlib import Path

try:
    import pytest
except ImportError:  # the checks run on pytest; say how to get it instead of a traceback
    sys.exit('The exercise checks need pytest. Install it with:  pip install -e ".[all]"')

from exercises import CHAPTERS, class_seed, parse_class_seed

HERE = Path(__file__).resolve().parent


_MISSING = re.compile(r"module 'exercises\.(?:solutions\.)?\w+' has no attribute '(\w+)'")


class _Tally:
    """Collects pass / fail / not-started counts from a pytest run, plus import errors and missing functions."""

    def __init__(self, module=None):   # progress (exercises/progress.py) needs only the counts
        self.module = module
        self.passed = self.failed = self.todo = 0
        self.import_errors = []     # pytest's report text for each module that failed to import
        self.missing = set()        # functions a check asked for that the exercise file doesn't define
        self.hints = []             # one line per failing check: its hint, or the error and where it happened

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
                self.hints.append(_hint(report, self.module))


def _hint(report, module):
    """A failing check in one line, as a screen reader or a quick reader wants it (#160): the check's own hint, without
    pytest's `assert ... where ...` explanation, or an error with the line of the exercise file it came from."""
    crash = getattr(report.longrepr, "reprcrash", None)
    message = crash.message if crash else str(report.longrepr)
    if message.startswith("AssertionError: "):
        return message[len("AssertionError: "):].split("\nassert ")[0].strip()
    if message.startswith("assert "):          # a bare assert without a hint
        return message.splitlines()[0]
    first = message.splitlines()[0]
    if crash and Path(crash.path).name == f"{module}.py":   # an error raised in the learner's own file: say where
        return f"line {crash.lineno}: {first}"
    return first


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


def _run_checks(title, module, test_file, what) -> bool:
    """Run one check file and print a verdict for exercises/<module>.py. True when every check passes."""
    tally = _Tally(module)
    print(f"\n=== {title}: exercises/{module}.py ===")
    code = pytest.main([str(test_file), "-q", "--no-header", "-p", "no:cacheprovider",
                        "--tb=no", "-rN"], plugins=[tally])     # each failure is printed once, below
    ran = tally.passed + tally.failed + tally.todo
    if tally.import_errors:
        print(tally.import_errors[0])   # the traceback pytest doesn't print with --tb=no
        print(f"✗ exercises/{module}.py could not be imported, so none of its checks ran.")
        print(f"  {_where(tally.import_errors[0], module)}")
        print("  Fix that (the full traceback is above) and run again.")
    elif ran == 0 or code not in (pytest.ExitCode.OK, pytest.ExitCode.TESTS_FAILED):
        print(f"✗ No checks ran for {what} (pytest exit code {int(code)}). "
              "Please report this as a bug.")
    elif tally.failed:
        for hint, count in Counter(tally.hints).items():   # the same error from every check is printed once
            print(f"  ✗ {hint}" + (f" ({count} checks)" if count > 1 else ""))
        for name in sorted(tally.missing):
            print(f"✗ exercises/{module}.py has no function {name}(). Did you rename or delete it?")
        print(f"✗ {tally.failed} check(s) failing. Read the hints above, fix, and run again.")
    elif tally.todo:
        print(f"… {tally.todo} check(s) waiting: replace the NotImplementedError lines to start.")
    else:
        print(f"✓ All {tally.passed} checks pass. Nice work!")
    ok = not tally.import_errors and ran > 0 and not tally.failed and not tally.todo
    return ok and code in (pytest.ExitCode.OK, pytest.ExitCode.TESTS_FAILED)


def check(chapters) -> int:
    seed = class_seed()   # the checks' conftest fixes it for the run, before any exercise file is imported
    variant = f", class variant {seed}" if seed else ""
    results = [_run_checks(f"Chapter {chapter}{variant}", CHAPTERS[chapter], HERE / "checks" / f"test_ch{chapter}.py",
                           f"chapter {chapter}") for chapter in chapters]
    return 0 if all(results) else 1


def challenge(seeds=None, as_json=False) -> int:
    from exercises import challenges, load

    seeds = tuple(seeds) if seeds else challenges.DEFAULT_SEEDS
    entries = load("my_challenges")
    reference = importlib.import_module("exercises.solutions.my_challenges")
    if not as_json:
        print(f"Scoring your entries and par on scene seeds {', '.join(map(str, seeds))} (the score is the median)...")
    yours = challenges.score(entries, seeds)
    par = challenges.score(reference, seeds)
    if as_json:
        print(challenges.result_json(yours, par, seeds, entries.__file__))
    else:
        def cell(result, fmt):
            return "invalid" if result["problem"] else fmt.format(result["score"])

        print(f"\n{'challenge':20s} {'score (lower wins)':20s} {'you':>10s} {'par':>10s}")
        print("-" * 64)
        for name, label, _unit, _scorer, _key, decimals in challenges.CHALLENGES:
            fmt = "{:d}" if not decimals else "{:.2f}"
            print(f"{name:20s} {label:20s} {cell(yours[name], fmt):>10s} {cell(par[name], fmt):>10s}")
        for name in yours:
            if yours[name]["problem"]:
                print(f"\nYour {name} entry was disqualified: {yours[name]['problem']}")
        print("\nTo post your result: python -m exercises challenge --json")
    if any(result["problem"] for result in par.values()):
        print("\nThe reference entry is invalid: please report this as a bug.", file=sys.stderr)
        return 1
    return 1 if any(result["problem"] for result in yours.values()) else 0


def capstone(seeds=None, as_json=False) -> int:
    from exercises import capstone as referee
    from exercises import challenges, load

    seeds = tuple(seeds) if seeds else challenges.DEFAULT_SEEDS
    entry = load("my_capstone")
    reference = importlib.import_module("exercises.solutions.my_capstone")
    helpers_ok = True
    if not as_json:
        helpers_ok = _run_checks("Capstone helpers", "my_capstone", HERE / "checks" / "test_capstone.py", "the capstone")
        print(f"\nScoring pick_and_place and par on scene seeds {', '.join(map(str, seeds))} "
              "(the score is the median; this takes a few seconds per seed)...")
    yours = referee.score(entry, seeds)
    par = yours if entry is reference else referee.score(reference, seeds)
    if as_json:
        print(challenges.result_json(yours, par, seeds, entry.__file__, table=referee.CAPSTONE))
    else:
        def cell(result, decimals):
            return "invalid" if result["problem"] else f"{result['score']:.{decimals}f}"

        print(f"\n{'capstone':20s} {'score (lower wins)':22s} {'you':>10s} {'par':>10s}")
        print("-" * 66)
        for name, label, _unit, _scorer, _key, decimals in referee.CAPSTONE:
            print(f"{name:20s} {label:22s} {cell(yours[name], decimals):>10s} {cell(par[name], decimals):>10s}")

        def badge(result):
            return "yes" if referee.no_spill(result) else "no"

        print(f"{'no-spill badge':20s} {'cup within 10 deg':22s} {badge(yours):>10s} {badge(par):>10s}")
        problem = yours["capstone-duration"]["problem"]
        if problem:
            print(f"\nYour entry was disqualified: {problem}")
        print("\nTo post your result: python -m exercises capstone --json")
    if par["capstone-duration"]["problem"]:
        print(f"\nThe reference entry is invalid ({par['capstone-duration']['problem']}): please report this as a bug.",
              file=sys.stderr)
        return 1
    return 0 if helpers_ok and not yours["capstone-duration"]["problem"] else 1


def _class_seed_arg(text: str) -> int:
    try:
        return parse_class_seed(text)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from None


# What the output uses that a console may not have (Windows' cp1252 has no ✓ or ✗), and what to print instead.
_PLAIN = {"✓": "OK", "✗": "X", "…": "...", "·": "-", "—": "-", "–": "-", "²": "^2", "³": "^3", "°": " deg"}


def _plain_text(error: UnicodeEncodeError):
    return "".join(_PLAIN.get(c, "?") for c in error.object[error.start:error.end]), error.end


def _safe_console() -> None:
    """Print on any console: where the output's encoding has no ✓ (cp1252 when redirected on Windows, an ASCII
    terminal), symbols become their plain-text stand-ins instead of crashing the command with UnicodeEncodeError."""
    codecs.register_error("exercises-plain", _plain_text)
    for stream in (sys.stdout, sys.stderr):
        try:
            "✓✗…·—²".encode(stream.encoding or "utf-8")
        except (UnicodeEncodeError, LookupError):
            if hasattr(stream, "reconfigure"):
                stream.reconfigure(errors="exercises-plain")


def main(argv=None) -> int:
    _safe_console()
    parser = argparse.ArgumentParser(prog="python -m exercises", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("list", help="list the exercises")
    sub.add_parser("progress", help="where you are: every chapter's checks, and the challenges against par")
    check_cmd = sub.add_parser("check", help="check one chapter (e.g. 05) or all")
    check_cmd.add_argument("chapter", choices=[*CHAPTERS, "all"])
    check_cmd.add_argument("--class-seed", type=_class_seed_arg, metavar="N",
                           help="check on a class variant of the random inputs (0, the default, is the public one)")
    challenge_cmd = sub.add_parser("challenge", help="score my_challenges.py against par")
    challenge_cmd.add_argument("--scene-seed", type=int, nargs="+", metavar="SEED",
                               help="score on these scene variants (default 1 2 3; 0 is the public demo 00 scene)")
    challenge_cmd.add_argument("--json", action="store_true", help="print the result as JSON, to paste into a Discussion")
    capstone_cmd = sub.add_parser("capstone", help="optional: check my_capstone.py's helpers, then score it against par")
    capstone_cmd.add_argument("--scene-seed", type=int, nargs="+", metavar="SEED",
                              help="score on these scene variants (default 1 2 3; 0 is the public scene)")
    capstone_cmd.add_argument("--json", action="store_true", help="print the result as JSON, to paste into a Discussion")
    for cmd in (check_cmd, challenge_cmd, capstone_cmd):
        cmd.add_argument("--solutions", action="store_true",
                         help="use the reference solutions (what CI does)")
    args = parser.parse_args(argv)

    if getattr(args, "solutions", False):
        os.environ["EXERCISES_SOLUTIONS"] = "1"
    if getattr(args, "class_seed", None) is not None:
        os.environ["EXERCISES_CLASS_SEED"] = str(args.class_seed)
    try:   # checked once, up front, for every command: a bad EXERCISES_CLASS_SEED is a usage error, not 6 failures
        class_seed()
    except ValueError as exc:
        parser.error(f"EXERCISES_CLASS_SEED: {exc}")
    if args.command == "progress":
        from exercises.progress import progress
        return progress()
    if args.command == "list":
        for chapter, module in CHAPTERS.items():
            print(f"  {chapter}  exercises/{module}.py")
        print("  --  exercises/my_challenges.py  (python -m exercises challenge)")
        print("  --  exercises/my_capstone.py    (optional: python -m exercises capstone)")
        return 0
    if args.command == "check":
        return check(list(CHAPTERS) if args.chapter == "all" else [args.chapter])
    if args.command == "capstone":
        return capstone(args.scene_seed, args.json)
    return challenge(args.scene_seed, args.json)


if __name__ == "__main__":
    sys.exit(main())
