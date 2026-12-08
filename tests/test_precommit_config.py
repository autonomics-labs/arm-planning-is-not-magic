"""The pre-commit hooks install on every Python the course supports (#159).

pre-commit builds every hook's environment before running any hook, so one dependency that can't install on a
supported Python stops ruff and the whitespace hooks too, and every `git commit` after `pre-commit install`.
"""

from pathlib import Path

import yaml
from packaging.requirements import Requirement

REPO = Path(__file__).resolve().parents[1]
# Lowest Python each pinned hook dependency installs on, from its release's Requires-Python on PyPI.
NEEDS = {("pillow", "13.0.0"): (3, 11), ("pillow", "12.3.0"): (3, 10), ("pyoxipng", "9.1.1"): (3, 8)}


def _supported():
    """The Python versions CI tests the course on (the same 3.10-3.13 that CONTRIBUTING lists)."""
    ci = yaml.safe_load((REPO / ".github" / "workflows" / "ci.yml").read_text())
    versions = ci["jobs"]["test"]["strategy"]["matrix"]["python-version"]
    return [tuple(int(part) for part in v.split(".")) for v in versions]


def _hook_dependencies():
    config = yaml.safe_load((REPO / ".pre-commit-config.yaml").read_text())
    for repo in config["repos"]:
        for hook in repo["hooks"]:
            for dep in hook.get("additional_dependencies", []):
                yield hook["id"], Requirement(dep)


def test_every_hook_dependency_installs_on_every_supported_python():
    supported = _supported()
    assert (3, 10) in supported
    for python in supported:
        env = {"python_version": f"{python[0]}.{python[1]}", "python_full_version": f"{python[0]}.{python[1]}.0"}
        chosen = {}
        for hook, req in _hook_dependencies():
            if req.marker is not None and not req.marker.evaluate(env):
                continue
            assert (hook, req.name) not in chosen, f"{hook}: two pins of {req.name} for Python {env['python_version']}"
            pins = [spec.version for spec in req.specifier if spec.operator == "=="]
            assert len(pins) == 1, f"{hook}: {req} is not pinned to one version"
            chosen[hook, req.name] = pins[0]
            needs = NEEDS.get((req.name, pins[0]))
            assert needs is not None, f"add {req.name}=={pins[0]}'s Requires-Python to NEEDS"
            assert python >= needs, f"{hook}: {req.name}=={pins[0]} needs Python {needs}, not {python}"
        assert ("optimize-images", "pillow") in chosen and ("optimize-images", "pyoxipng") in chosen
