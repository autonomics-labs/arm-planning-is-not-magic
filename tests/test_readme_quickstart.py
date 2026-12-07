"""The home page's "Your first plan" example: its printed table is the one source of every number around it.

- On the platform the README names (macOS arm64, OMPL 2.0.1), running the snippet prints exactly the table shown.
- Everywhere, the snippet shows the pattern the README promises ("the pattern stays the same").
- The prose's numbers (55.9 s, 8.0 s, ...) are the table's, rounded.
"""

import importlib.metadata
import os
import platform
import re
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
README = (ROOT / "README.md").read_text()
SECTION = README[README.index("## Your first plan, step by step"):README.index("## What you'll learn")]
SNIPPET = re.search(r"```python\n(.*?)```", SECTION, re.S).group(1)
TABLE = re.search(r"```text\n(.*?)```", SECTION, re.S).group(1)
PROSE = SECTION[SECTION.index(TABLE) + len(TABLE):]


def rows(table):
    """{name: (waypoints, length, stop at each, one curve)} from the printed table."""
    found = re.findall(r"^(\S.*?)\s+(\d+)\s+([\d.]+) rad\s+([\d.]+) s\s+([\d.]+) s$", table, re.M)
    return {name: (int(n), float(length), float(stop), float(curve)) for name, n, length, stop, curve in found}


def test_the_prose_quotes_the_table():
    table = rows(TABLE)
    raw, short, curve = table["raw RRT-Connect"], table["shortcut"], table["smooth_path"]
    prose = " ".join(PROSE.split())
    for quoted in (f"**{raw[2]:.1f} s**", f"raw path's {raw[0]} waypoints", f"**{raw[3]:.1f} s**",
                   f"leaving {short[0]} waypoints", f"Its {curve[0]} samples would mean {curve[0]} stops ({curve[2]:.1f} s)",
                   f"they take {curve[3]:.1f} s", f"**about {raw[3] / curve[3]:.1f}× faster",
                   f"({raw[3]:.1f} s), and more than {int(raw[2] / curve[3]) // 5 * 5}× faster"):
        assert quoted in prose, f"the README's prose should say {quoted!r}, from its table"


@pytest.mark.ompl
@pytest.mark.slow
def test_the_snippet_prints_the_table_on_its_platform_and_the_pattern_everywhere():
    result = subprocess.run([sys.executable, "-c", SNIPPET], cwd=ROOT, capture_output=True, text=True, timeout=300,
                            env={**os.environ, "PYTHONPATH": str(ROOT), "MPLBACKEND": "Agg"})
    assert result.returncode == 0, result.stderr[-3000:]
    printed = result.stdout[result.stdout.index(TABLE.splitlines()[0]):]  # from the header line
    table = rows(printed)
    raw, short, curve = table["raw RRT-Connect"], table["shortcut"], table["smooth_path"]
    assert raw[2] > 3 * raw[3], "stopping at each raw waypoint should be much slower than one curve"
    assert short[0] < raw[0] and short[1] < raw[1], "shortcutting should leave fewer waypoints and a shorter path"
    assert curve[0] == 100 and curve[2] > curve[3], "smooth_path's 100 samples, timed as stops, are slower"
    assert curve[3] < raw[3], "the smoothed curve should be faster than the raw path timed the same way"
    if (platform.system(), platform.machine(), importlib.metadata.version("ompl")) == ("Darwin", "arm64", "2.0.1"):
        assert printed.strip() == TABLE.strip(), "the README's table is out of date: paste this run's output"
