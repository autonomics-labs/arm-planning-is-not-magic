"""The "Run in your browser (beta)" build: which notebooks go in, that their imports work under the browser's
constraints, and that every badge and note in the docs is the one tools/build_lite.py defines."""

import ast
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
import build_lite  # noqa: E402

COLAB = "https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/{nb}.ipynb"
PAGES = [REPO / "README.md", *sorted((REPO / "docs").glob("[01][0-9]_*.md"))]


def _top_level(notebook):
    """The top-level package names a notebook imports."""
    names = set()
    for statement in build_lite.notebook_imports(notebook):
        node = ast.parse(statement).body[0]
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            names.add(node.module.split(".")[0])
        else:                                                   # importlib.import_module("...")
            names.add(node.value.args[0].value.split(".")[0])
    return names


def test_every_numbered_chapter_notebook_is_in_the_browser_or_explained():
    # The browser beta is frozen to the numbered course notebooks; optional appendices run locally or in Colab.
    every = {p.stem for p in (REPO / "notebooks").glob("[0-9][0-9]_*.ipynb")}
    assert set(build_lite.IN_BROWSER) | set(build_lite.NEEDS_INSTALL) == every
    assert not set(build_lite.IN_BROWSER) & set(build_lite.NEEDS_INSTALL)


@pytest.mark.parametrize("notebook", build_lite.NEEDS_INSTALL)
def test_a_notebook_left_out_really_imports_a_package_the_browser_lacks(notebook):
    assert _top_level(notebook) & set(build_lite.NO_BROWSER_BUILD)


# What the browser can't load is made unimportable; then every import a notebook runs is run, from a copy staged
# exactly as the build stages it. A course module that imports Ruckig, toppra, OMPL or viser at its top level,
# directly or through another module (as demo 10 is imported by notebook 10), fails here and not in a learner's
# browser. Course modules must come from the staged copy, not the editable install: a file the build forgets to
# stage fails too.
_RUN_IMPORTS = """
import importlib, json, sys
staged = sys.argv[1]
for name in {blocked}:
    sys.modules[name] = None
sys.path.insert(0, staged)
{statements}
course = {{n: m.__file__ for n, m in sys.modules.items() if m is not None and n.split(".")[0] in {roots}
          and getattr(m, "__file__", None)}}
print(json.dumps(course))
"""


@pytest.fixture(scope="module")
def staged(tmp_path_factory):
    contents = tmp_path_factory.mktemp("lite") / "contents"
    build_lite.stage(contents)
    return contents


@pytest.mark.parametrize("notebook", build_lite.IN_BROWSER)
def test_a_browser_notebooks_imports_work_without_the_packages_the_browser_lacks(notebook, staged):
    statements = build_lite.notebook_imports(notebook)
    roots = list(build_lite.PACKAGES) + ["demos", "robots"]
    code = _RUN_IMPORTS.format(blocked=list(build_lite.NO_BROWSER_BUILD), statements="\n".join(statements),
                               roots=roots)
    run = subprocess.run([sys.executable, "-c", code, str(staged)], cwd=staged / "notebooks", capture_output=True,
                         text=True, env={**{k: v for k, v in os.environ.items() if k != "PYTHONPATH"},
                                                   "MPLBACKEND": "Agg"})
    assert run.returncode == 0, f"{notebook} can't import in the browser:\n{run.stderr[-2000:]}"
    course = json.loads(run.stdout.splitlines()[-1])
    outside = {name: path for name, path in course.items() if not path.startswith(str(staged))}
    assert not outside, f"not staged, so missing in the browser: {outside}"


def test_the_staged_contents_have_the_robot_but_not_its_meshes(staged):
    assert (staged / "robots" / "ur5" / "ur5.urdf").is_file()
    assert not (staged / "robots" / "ur5" / "meshes").exists()
    assert sorted(p.stem for p in (staged / "notebooks").glob("*.ipynb")) == sorted(build_lite.IN_BROWSER)


@pytest.mark.parametrize("page", PAGES, ids=lambda p: p.name)
def test_every_badge_and_note_is_the_one_build_lite_defines(page):
    text = page.read_text()
    lines = text.splitlines()
    for notebook in build_lite.IN_BROWSER:
        for line in (line for line in lines if COLAB.format(nb=notebook) in line):
            assert build_lite.BADGE.format(nb=notebook) in line, f"{page.name}: no browser badge next to Colab"
            if page.parent.name == "docs":   # a chapter page says what tapping it costs, right after it
                assert build_lite.BADGE.format(nb=notebook) + build_lite.SIZE_NOTE in line, f"{page.name}: no size note"
    for notebook, why in build_lite.NEEDS_INSTALL.items():
        if COLAB.format(nb=notebook) in text and page.parent.name == "docs":
            assert build_lite.NOTE.format(why=why) in text, f"{page.name}: the note for {notebook} is missing"
        assert f"path=notebooks/{notebook}.ipynb" not in text
    exact = sum(text.count(build_lite.BADGE.format(nb=nb)) for nb in build_lite.IN_BROWSER)
    assert text.count("/lite/lab/") == exact, f"{page.name}: a hand-edited browser badge"
    assert text.count("Not in the browser beta") == sum(
        text.count(build_lite.NOTE.format(why=why)) for why in build_lite.NEEDS_INSTALL.values())


# --- zero third-party requests (owner's decision): Pyodide served from /lite/ ----------------------------------


def test_the_kernel_never_falls_back_to_pypi():
    config = json.loads((REPO / "tools" / "lite" / "jupyter-lite.json").read_text())
    kernel = config["jupyter-config-data"]["litePluginSettings"]["@jupyterlite/pyodide-kernel-extension:kernel"]
    assert kernel["disablePyPIFallback"] is True
    assert set(kernel["loadPyodideOptions"]["packages"]) <= set(build_lite.PYODIDE_PACKAGES)


def test_the_staged_notebooks_load_no_remote_image(staged):
    for notebook in build_lite.IN_BROWSER:
        text = (staged / "notebooks" / f"{notebook}.ipynb").read_text(encoding="utf-8")
        assert not re.search(r"!\[[^\]]*\]\(https?://|<img[^>]+src=\\?\"https?://", text), notebook
        assert "colab.research.google.com/github/" in text          # the Colab link itself stays


def test_a_badge_becomes_a_text_link():
    badge = "[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.example/nb)"
    assert build_lite.offline_markdown(badge) == "[Open in Colab](https://colab.example/nb)"
    assert build_lite.offline_markdown("![plot](https://x.example/p.png)") == "[plot](https://x.example/p.png)"
    assert build_lite.offline_markdown("![local](figures/p.png)") == "![local](figures/p.png)"


def test_the_package_closure_follows_dependencies_whatever_their_spelling():
    lock = {"packages": {"numpy": {"depends": []}, "matplotlib": {"depends": ["numpy", "python_dateutil"]},
                         "python-dateutil": {"depends": ["six"]}, "six": {"depends": []}, "unused": {"depends": []}}}
    assert build_lite.package_closure(lock, ["matplotlib"]) == ["matplotlib", "numpy", "python-dateutil", "six"]


def test_a_download_with_the_wrong_sha256_is_never_shipped(tmp_path):
    source = tmp_path / "pkg.whl"
    source.write_bytes(b"real")
    good = hashlib.sha256(b"real").hexdigest()
    cache = tmp_path / "cache"
    assert build_lite.fetch(source.as_uri(), good, cache).read_bytes() == b"real"
    source.write_bytes(b"swapped")
    (cache / "pkg.whl").unlink()
    with pytest.raises(RuntimeError, match="sha256 mismatch"):
        build_lite.fetch(source.as_uri(), good, cache)
    assert not (cache / "pkg.whl").exists()


def _chapters(notebooks):
    """'01–07 and 10' for notebooks 01..07 and 10: runs of consecutive chapters, as the docs write them."""
    nums, runs = sorted(int(nb[:2]) for nb in notebooks), []
    for n in nums:
        if runs and n == runs[-1][1] + 1:
            runs[-1][1] = n
        else:
            runs.append([n, n])
    parts = [f"{a:02d}–{b:02d}" if b > a else f"{a:02d}" for a, b in runs]
    return ", ".join(parts[:-1]) + " and " + parts[-1] if len(parts) > 1 else parts[0]


def test_the_kit_offers_the_browser_route_as_build_lite_defines_it():
    """A Chromebook lab with no Google accounts needs the browser route, with the right chapters (#145). (The teaching
    guide's lab-setup table, which also named them, is now in the instructors' repository.)"""
    chapters = _chapters(build_lite.IN_BROWSER)
    kit = " ".join((REPO / "instructor" / "README.md").read_text(encoding="utf-8").split())
    assert f"with no account, for chapters {chapters}" in kit


_FLOAT_WARNINGS = """
import sys, warnings
sys.platform = {platform!r}                        # before `import core`: what sys.platform is under Pyodide
import core
names = ("width", "height", "x", "y")
with warnings.catch_warnings(record=True) as caught:   # the filters as they are, not reset
    for name in names:
        warnings.warn(f"The {{name}} parameter as float was deprecated in Matplotlib 3.10 and will be removed in "
                      f"3.12. Use int({{name}}) instead.", DeprecationWarning)
    warnings.warn("Some other deprecation", DeprecationWarning)
print(sorted(str(w.message)[:24] for w in caught))
"""


@pytest.mark.parametrize("platform", ["emscripten", "linux"])
def test_only_the_browser_hides_matplotlibs_false_int_as_float_warnings(platform):
    """Pyodide's matplotlib 3.10 build calls the ints matplotlib passes floats, and warns at the learner's
    plt.tight_layout(). `import core` hides exactly those four messages in the browser; anywhere else, and any other
    deprecation, still shows."""
    out = subprocess.run([sys.executable, "-c", _FLOAT_WARNINGS.format(platform=platform)], cwd=REPO,
                         capture_output=True, text=True, check=True).stdout
    shown = ast.literal_eval(out)
    assert "Some other deprecation" in shown
    assert len(shown) == (1 if platform == "emscripten" else 5)
