"""The Python versions the course states are the ones CI tests: pyproject's classifiers and CI's test matrix agree,
and the OMPL marker installs OMPL on exactly those (it has no wheel for a newer Python yet)."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_classifiers_ci_and_the_ompl_marker_agree():
    pyproject = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert re.search(r'^requires-python = ">=3\.10"$', pyproject, re.M)           # no upper cap
    stated = re.findall(r'"Programming Language :: Python :: (3\.\d+)"', pyproject)
    ci = (ROOT / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
    job = ci[ci.index("\n  test:\n"):]
    tested = re.findall(r'"(3\.\d+)"', re.search(r"^\s+python-version: \[(.*)\]$", job, re.M).group(1))
    assert stated == tested and stated[0] == "3.10"

    # OMPL is installed on every tested Python, and skipped on newer ones, where it has no wheel.
    marker = re.search(r"""^planning = \["ompl>=[\d.]+; python_version < '(3\.\d+)'"\]""", pyproject, re.M)
    assert marker, "the planning extra must skip OMPL where it has no wheel"
    first_without = tuple(map(int, marker.group(1).split(".")))
    assert all(tuple(map(int, v.split("."))) < first_without for v in tested)
    setup = (ROOT / "docs" / "00_setup.md").read_text(encoding="utf-8")
    assert f"Python {tested[0]}–{tested[-1]}: the versions CI tests" in setup



def test_requirements_txt_states_the_same_lower_bounds_as_pyproject():
    """requirements.txt mirrors pyproject.toml's runtime dependencies and the OMPL extra, bounds and markers included."""
    pyproject = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    block = pyproject.split("\ndependencies = [", 1)[1].split("]", 1)[0]
    stated = re.findall(r'"([^"]+)"', block) + [re.search(r"^planning = \[\"(.+)\"\]$", pyproject, re.M).group(1)]
    lines = [line for line in (ROOT / "requirements.txt").read_text(encoding="utf-8").splitlines()
             if line.strip() and not line.startswith("#")]
    assert [line.replace('"', "'") for line in lines] == [spec.replace('"', "'") for spec in stated]


def test_ci_tests_the_declared_minimums_on_python_310():
    """CI's 3.10 entry installs each runtime dependency at its lower bound, so the bounds pyproject states are tested."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("minimums", ROOT / ".github" / "scripts" / "minimums.py")
    minimums = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(minimums)
    pyproject = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    block = pyproject.split("\ndependencies = [", 1)[1].split("]", 1)[0]
    bounds = [spec.replace(">=", "==") for spec in re.findall(r'"([^"]+)"', block)]
    assert minimums.minimums(pyproject) == bounds + ["viser==1.1.1"] and len(bounds) == 5   # and the 3D viewer's

    ci = (ROOT / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8")
    job = ci[ci.index("\n  test:\n"):ci.index("\n  notebooks:\n")]
    assert "MINIMUMS: ${{ matrix.python-version == '3.10' && 'yes' || '' }}" in job
    assert "python .github/scripts/minimums.py > minimums.txt" in job
    assert 'pip install -c minimums.txt -e ".[all,test]"' in job

    import pytest
    with pytest.raises(SystemExit, match="no plain lower bound"):
        minimums.minimums('[project]\ndependencies = [\n    "numpy",\n]\n')
