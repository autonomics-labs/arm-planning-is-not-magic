"""Print pip constraints that pin each runtime dependency to the lowest version pyproject.toml allows.

    python .github/scripts/minimums.py > minimums.txt && pip install -c minimums.txt -e ".[all,test]"

CI's Python 3.10 entry installs this way, so the declared minimums are tested on every run. Standard library only
(Python 3.10 has no tomllib); every dependency must have a `>=` lower bound, or this fails.
"""
import re
import sys
from pathlib import Path

PYPROJECT = Path(__file__).resolve().parents[2] / "pyproject.toml"


def minimums(text: str) -> list:
    block = text.split("\ndependencies = [", 1)[1].split("]", 1)[0]
    pins = []
    for spec in re.findall(r'"([^"]+)"', block):
        match = re.fullmatch(r"([A-Za-z0-9_.-]+)>=([0-9][0-9A-Za-z.]*)", spec)
        if not match:
            raise SystemExit(f"{PYPROJECT.name}: {spec!r} has no plain lower bound to test")
        pins.append(f"{match[1]}=={match[2]}")
    return pins


if __name__ == "__main__":
    print("\n".join(minimums(PYPROJECT.read_text(encoding="utf-8"))))
    sys.exit(0)
