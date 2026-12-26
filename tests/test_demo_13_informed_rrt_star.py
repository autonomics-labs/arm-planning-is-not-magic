"""Demo 13 (Informed RRT*): the default command runs, prints its three variants and finds collision-free paths."""

import os
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
DEMO_PATH = REPO_ROOT / "demos" / "13_informed_rrt_star.py"


def _run(*args, check=True):
    env = dict(os.environ, HEADLESS="1", MPLBACKEND="Agg", PYTHONPATH=str(REPO_ROOT))
    return subprocess.run(
        [sys.executable, str(DEMO_PATH), *args],
        cwd=REPO_ROOT, env=env, capture_output=True, text=True, check=check, timeout=120,
    )


def test_demo_13_default_run_compares_the_three_variants():
    out = _run("--headless", "--iters", "800").stdout
    for name in ("rrt_star as shipped", "kept going, uniform", "informed"):
        assert name in out
    assert out.count("True") == 3 and "False" not in out, "every final path must be collision-free at 0.01 rad"
    assert "informed sampling draws from 1 in" in out


def test_demo_13_ompl_rows_are_refused_on_the_full_box():
    proc = _run("--full", "--ompl", check=False)
    assert proc.returncode == 2 and "one-turn box" in proc.stderr
