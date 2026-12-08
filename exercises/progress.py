"""python -m exercises progress: where you are, read from your files now. Nothing is stored or sent.

Built only from what the course already has:
- every chapter's checks, run quietly with the same tally as ``check`` (done, failing, not started, can't import);
- the challenges, scored against par as ``challenge`` does (a few seconds);
- the optional capstone, if this course has it: its helpers' checks, and whether ``pick_and_place`` is still the stub.
  Scoring the capstone takes about 15 s, so progress names the command instead.
"""

import ast
import contextlib
import importlib
import io
import re

import pytest

from exercises import CHAPTERS, class_seed, use_solutions
from exercises.__main__ import HERE, _Tally, _where

MAIN_PATH = [f"{n:02d}" for n in range(1, 11)]   # the main path's chapters with exercises; anything else in CHAPTERS is optional
READING_ONLY = ("12", "To a production robot")   # the main path's last chapter has no exercise


def title(module: str) -> str:
    """'Configuration space' from the exercise file's first line, 'Chapter 01 — Configuration space: ...'."""
    path = HERE / f"{module}.py"
    # A learner's file may be empty, or saved in another encoding (cp1252 on Windows): never a reason to crash.
    lines = path.read_text(encoding="utf-8", errors="replace").lstrip('"').splitlines() if path.exists() else []
    first = lines[0] if lines else ""
    found = re.search(r"—\s*(.+?):", first)
    return found.group(1) if found else module.split("_", 1)[-1].replace("_", " ")


def tally(test_file) -> _Tally:
    """Run one check file with all of pytest's output swallowed, and count its results."""
    counts, ctrl_c = _Tally(), _CtrlC()
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pytest.main([str(test_file), "-q", "--no-header", "-p", "no:cacheprovider", "--tb=no"], plugins=[counts, ctrl_c])
    if ctrl_c.pressed:   # pytest catches Ctrl-C: pass it on, rather than report a half-run chapter and carry on
        raise KeyboardInterrupt
    return counts


class _CtrlC:
    """Notices the Ctrl-C pytest catches. (Its exit code can't tell: a collection error returns INTERRUPTED too.)"""
    pressed = False

    def pytest_keyboard_interrupt(self, excinfo):
        self.pressed = excinfo is None or not excinfo.errisinstance(pytest.Session.Interrupted)


def status(counts: _Tally, module: str) -> tuple[bool, str]:
    """(done?, one line) for a tally, in the words ``check`` uses."""
    ran = counts.passed + counts.failed + counts.todo
    if counts.import_errors:
        return False, f"✗ can't import: {_where(counts.import_errors[0], module)}"[:100]
    if ran == 0:
        return False, "? no checks ran (please report this as a bug)"
    if counts.failed:
        return False, f"✗ {counts.failed} of {ran} checks failing"
    if counts.passed == 0:
        return False, "· not started"
    if counts.todo:
        return False, f"… {counts.passed} of {ran} checks pass, {counts.todo} not started"
    return True, f"✓ done ({ran} checks)"


def stub_untouched(path, function: str) -> bool | None:
    """Is ``function`` still the stub, its body only (a docstring and) ``raise NotImplementedError``? None when the file
    can't be parsed: the checks' line already says why. A NotImplementedError kept for a case you don't handle yet,
    after code of your own, doesn't make a written function "not written"."""
    if not path.exists():
        return True
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    except SyntaxError:
        return None
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == function:
            body = node.body[1:] if ast.get_docstring(node) is not None else node.body
            return (len(body) == 1 and isinstance(body[0], ast.Raise)
                    and "NotImplementedError" in ast.unparse(body[0]))
    return True


def challenge_lines() -> list[str]:
    from exercises import challenges, load

    seeds = challenges.DEFAULT_SEEDS
    lines = [f"Challenges (exercises/my_challenges.py, scored now on scenes {' '.join(map(str, seeds))}; lower wins):"]
    try:
        yours = challenges.score(load("my_challenges"), seeds)
    except Exception as exc:          # work in progress (a SyntaxError, an entry that raises): one line, not a crash
        return lines + [f"  ✗ can't run: {type(exc).__name__}: {exc}"[:100],
                        "    python -m exercises challenge  shows where"]
    par = challenges.score(importlib.import_module("exercises.solutions.my_challenges"), seeds)
    for name, _label, unit, _scorer, _key, decimals in challenges.CHALLENGES:
        def fmt(result):
            return f"{result['score']:.2f}" if decimals else f"{result['score']:d}"   # as `challenge` prints them
        mine, best = yours[name], par[name]
        if mine["problem"]:
            verdict = f"✗ invalid: {mine['problem']}"[:80]
        else:
            verdict = ("✓ beats par" if mine["score"] < best["score"] else "= par" if mine["score"] == best["score"]
                       else "behind par") + f": {fmt(mine)} vs {fmt(best)} {unit}"
        lines.append(f"  {name:20s} {verdict}")
    return lines


def progress() -> int:
    try:
        return _progress()
    except KeyboardInterrupt:
        print("\nStopped (Ctrl-C). Nothing was changed.")
        return 130


def _progress() -> int:
    which = "the reference solutions (EXERCISES_SOLUTIONS=1)" if use_solutions() else "your files"
    seed = class_seed()
    variant = f", with class variant {seed} of the checks' inputs" if seed else ""
    print(f"Your progress, read from {which} now{variant} (nothing is stored):\n")
    done, first_open = [], None
    optional = [nn for nn in CHAPTERS if nn not in MAIN_PATH]
    for nn in [nn for nn in CHAPTERS if nn in MAIN_PATH] + optional:
        if nn == (optional[0] if optional else None):
            print("\n  Optional:")
        module = CHAPTERS[nn]
        ok, line = status(tally(HERE / "checks" / f"test_ch{nn}.py"), module)
        print(f"  {nn}  {title(module)[:34]:34s} {line}")
        if nn in MAIN_PATH:
            done += [nn] if ok else []
            first_open = first_open or (None if ok else nn)
        if nn == MAIN_PATH[-1]:
            print(f"  {READING_ONLY[0]}  {READING_ONLY[1][:34]:34s} · reading only, no checks")
            print(f"  Main path (00-10 and 12): {len(done)} of the {len(MAIN_PATH)} chapters with exercises done.")
    capstone = HERE / ("solutions" if use_solutions() else "") / "my_capstone.py"
    if (HERE / "checks" / "test_capstone.py").exists():
        _, line = status(tally(HERE / "checks" / "test_capstone.py"), "my_capstone")
        print(f"  --  {'capstone helpers':34s} {line}")
        stub = stub_untouched(capstone, "pick_and_place")
        if stub:
            print("      pick_and_place: not written yet")
        elif stub is False:
            print("      pick_and_place: written. Score it with  python -m exercises capstone  (about 15 s)")
    print()
    for line in challenge_lines():
        print(line)
    finished = (f"the main path's exercises are done. Finish with chapter {READING_ONLY[0]} (reading only), then try the "
                "challenges, or an optional chapter.")
    print(f"\nNext: {'chapter ' + first_open + '  (python -m exercises check ' + first_open + ')' if first_open else finished}")
    return 0
