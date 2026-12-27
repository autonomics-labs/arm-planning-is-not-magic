"""Build "Run in your browser (beta)": a JupyterLite site with the notebooks that run under Pyodide.

    pip install -e ".[lite]"
    python tools/build_lite.py --output-dir site/lite

The Pages workflow runs this after the docs site's own checks, so /lite/ is a separate path: it never counts
against the site's page-weight budget.

What goes in: the notebooks in IN_BROWSER, the course packages and the one demo they import, and the URDF (the
meshes are only for the 3D viewer). The notebooks in NEEDS_INSTALL import a package that has no browser build.
Everything about the beta that the chapters repeat (the badge, the note, the split) is defined here, once;
tests/test_build_lite.py checks every copy against it.

Zero third-party requests (owner's decision): Pyodide, the packages the notebooks and the kernel load, and the one
wheel the kernel installs (`comm`) are served from /lite/ itself, and the notebooks' badge images become text links.
This build downloads them once (cached in --cache-dir) from where Pyodide publishes them, and checks each file: the
core's sha256 is pinned below, its pyodide-lock.json gives every package's sha256, and comm's is pinned too. Only
the files the beta needs ship: the core and the closure of PYODIDE_PACKAGES (about 45 MB), not the 350 MB
distribution. The kernel's PyPI fallback is off (tools/lite/jupyter-lite.json), so a missing package fails loudly
instead of quietly fetching from PyPI.
"""

import argparse
import ast
import hashlib
import json
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
LITE_DIR = REPO / "tools" / "lite"

PYODIDE_VERSION = "314.0.6"   # what jupyterlite-pyodide-kernel 0.8.7 (pyproject's `lite` extra) is built for
PYODIDE_CORE = (f"https://github.com/pyodide/pyodide/releases/download/{PYODIDE_VERSION}/pyodide-core-{PYODIDE_VERSION}.tar.bz2",
                "1016c31e39ce3764d9a418cbb491a392c802c1b86ccc1367f009f5c59bf8f5fd")
PYODIDE_CORE_FILES = ("pyodide.mjs", "pyodide.asm.mjs", "pyodide.asm.wasm", "python_stdlib.zip", "pyodide-lock.json")
PYODIDE_PACKAGES_URL = f"https://cdn.jsdelivr.net/pyodide/v{PYODIDE_VERSION}/full/"   # at build time only
PYODIDE_PACKAGES = ("numpy", "scipy", "matplotlib",   # the notebooks (jupyter-lite.json preloads them)
                    "micropip", "ipython", "jedi")     # the kernel: its installer, its shell, its completion
PIPLITE_WHEELS = (   # what the kernel installs with piplite, served from /lite/ instead of PyPI
    ("https://files.pythonhosted.org/packages/60/97/891a0971e1e4a8c5d2b20bbe0e524dc04548d2307fee33cdeba148fd4fc7/"
     "comm-0.2.3-py3-none-any.whl", "c615d91d75f7f04f095b30d1c1711babd43bdc6419c1be9886a85f2f4e489417"),
)
CACHE_DIR = Path.home() / ".cache" / "arm-planning-is-not-magic" / "lite"
SITE = "https://autonomics-labs.github.io/arm-planning-is-not-magic"

NO_BROWSER_BUILD = ("ruckig", "toppra", "ompl", "viser")   # pip packages Pyodide can't load
IN_BROWSER = (
    "01_configuration_space", "02_forward_kinematics", "03_ik_solutions", "04_collision_checking",
    "05_rrt_step_by_step", "06_path_smoothing", "07_path_vs_trajectory", "10_controllers_and_execution",
    "11_constrained_motion",
    "13_informed_rrt_star", "15_production_speed",
)
NEEDS_INSTALL = {   # notebook -> why, as NOTE says it
    "08_timing_comparison": "uses the real toppra's solver internals, which the browser's teaching port doesn't have",
    "09_ruckig_vs_toppra": "is about Ruckig, which has no browser build",
    "14_optimization_planning": "uses toppra (through demo A1's time parameterization), which has no browser build",
}
# Next to the Colab badge of every IN_BROWSER notebook (chapter pages and README), and the line under the Colab
# badge of every NEEDS_INSTALL notebook's chapter.
BADGE = ("[![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter"
         "&logoColor=white)](" + SITE + "/lite/lab/index.html?path=notebooks/{nb}.ipynb)")
# On a chapter page, the badge is followed by what tapping it costs: Python and its packages download on the first
# visit (measured, README "Three ways in"), which on a slow phone connection takes minutes. Cached after that.
# (README's course map keeps the badge alone: its "Three ways in" says the size where the doors are explained.)
SIZE_NOTE = " *(the first visit downloads about 55 MB)*"
NOTE = "*Not in the browser beta: this notebook {why}, so use Colab or a local install.*"

PACKAGES = ("core", "planners", "parameterization", "visualization")
ROBOT_FILES = ("robots/__init__.py", "robots/ur5/__init__.py", "robots/ur5/ur5.urdf")
DEMO_FILES = ("demos/__init__.py", "demos/10_tracking_controller.py",   # notebooks 10, 11 and 13 are built on demos 10, 11 and 13
              "demos/11_constrained_motion.py", "demos/13_informed_rrt_star.py",
              "demos/00_start_here.py", "demos/05_planners_3d.py",   # the two demos 13 imports
              "demos/15_production_speed.py")   # notebook 15 (it imports demo 00 too)


def notebook_imports(notebook: str) -> list[str]:
    """The import statements a notebook runs, as code: every `import`/`from ... import` (outside a try block,
    which may be guarding an optional import) and every `importlib.import_module("...")` with a literal name."""
    cells = json.loads((REPO / "notebooks" / f"{notebook}.ipynb").read_text())["cells"]
    statements = []
    for cell in cells:
        if cell["cell_type"] != "code":
            continue
        source = "".join(cell["source"])
        lines = [line[: len(line) - len(line.lstrip())] + "pass" if line.lstrip().startswith(("%", "!")) else line
                 for line in source.splitlines()]                     # IPython magics and shell lines: not Python
        tree = ast.parse("\n".join(lines))
        guarded = {id(n) for node in ast.walk(tree) if isinstance(node, ast.Try) for n in ast.walk(node)}
        for node in ast.walk(tree):
            if id(node) in guarded:
                continue
            if isinstance(node, (ast.Import, ast.ImportFrom)) and not getattr(node, "level", 0):
                statements.append(ast.unparse(node))
            elif (isinstance(node, ast.Call) and getattr(node.func, "attr", getattr(node.func, "id", "")) == "import_module"
                  and node.args and isinstance(node.args[0], ast.Constant)):
                statements.append(f"importlib.import_module({node.args[0].value!r})")
    return statements


def _name(package: str) -> str:
    return re.sub(r"[-_.]+", "-", package).lower()


def package_closure(lock: dict, roots=PYODIDE_PACKAGES) -> list[str]:
    """`roots` and everything they depend on, by pyodide-lock.json, as the lock's package entries' keys."""
    packages = {_name(key): key for key in lock["packages"]}
    seen, todo = set(), [_name(root) for root in roots]
    while todo:
        name = todo.pop()
        if name not in seen:
            seen.add(name)
            todo += [_name(dep) for dep in lock["packages"][packages[name]].get("depends", [])]
    return sorted(packages[name] for name in seen)


def fetch(url: str, sha256: str, cache: Path) -> Path:
    """`url`'s file, downloaded once into `cache`, and only if its sha256 is the one expected."""
    path = cache / url.rsplit("/", 1)[1]
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != sha256:
        cache.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(url, timeout=120) as response:   # noqa: S310 (fixed https URLs)
            data = response.read()
        if hashlib.sha256(data).hexdigest() != sha256:
            raise RuntimeError(f"{url}: sha256 mismatch, refusing to ship it")
        path.write_bytes(data)
    return path


def stage_pyodide(into: Path, cache: Path) -> int:
    """Pyodide's core and PYODIDE_PACKAGES' closure in `into` (the lite dir's static/pyodide). Returns its bytes."""
    with tempfile.TemporaryDirectory() as tmp:
        with tarfile.open(fetch(*PYODIDE_CORE, cache)) as tar:
            tar.extractall(tmp, filter="data")
        into.mkdir(parents=True)
        for name in PYODIDE_CORE_FILES:
            shutil.copy2(Path(tmp) / "pyodide" / name, into / name)
    lock = json.loads((into / "pyodide-lock.json").read_text())
    for key in package_closure(lock):
        entry = lock["packages"][key]
        shutil.copy2(fetch(PYODIDE_PACKAGES_URL + entry["file_name"], entry["sha256"], cache), into / entry["file_name"])
    return sum(p.stat().st_size for p in into.iterdir())


_BADGE_IMAGE = re.compile(r"\[!\[([^\]]*)\]\(https?://[^)\s]+\)\]\(([^)\s]+)\)")   # [![alt](https://img)](link)
_IMAGE = re.compile(r"!\[([^\]]*)\]\((https?://[^)\s]+)\)")                        # ![alt](https://img)


def offline_markdown(text: str) -> str:
    """A notebook's Markdown with every remote image (a badge, say) as a text link: a link is not a request."""
    return _IMAGE.sub(r"[\1](\2)", _BADGE_IMAGE.sub(r"[\1](\2)", text))


def stage(contents: Path) -> None:
    """Lay the files out as in the repo, so each notebook's first cell finds the packages one folder up."""
    for package in PACKAGES:
        shutil.copytree(REPO / package, contents / package, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    for name in ROBOT_FILES + DEMO_FILES:
        (contents / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(REPO / name, contents / name)
    (contents / "notebooks").mkdir()
    for notebook in IN_BROWSER:
        nb = json.loads((REPO / "notebooks" / f"{notebook}.ipynb").read_text(encoding="utf-8"))
        for cell in nb["cells"]:
            if cell["cell_type"] == "markdown":
                cell["source"] = offline_markdown("".join(cell["source"]))
        (contents / "notebooks" / f"{notebook}.ipynb").write_text(json.dumps(nb, indent=1, ensure_ascii=False) + "\n",
                                                                  encoding="utf-8")
    shutil.copy2(LITE_DIR / "README.md", contents / "README.md")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--output-dir", type=Path, default=REPO / "site" / "lite")
    parser.add_argument("--cache-dir", type=Path, default=CACHE_DIR, help="downloads, kept between builds")
    args = parser.parse_args(argv)
    with tempfile.TemporaryDirectory() as tmp:
        contents, lite_dir = Path(tmp) / "contents", Path(tmp) / "lite"
        stage(contents)
        shutil.copytree(LITE_DIR, lite_dir)
        pyodide_bytes = stage_pyodide(lite_dir / "static" / "pyodide", args.cache_dir)   # the build serves it from here
        wheels = [str(fetch(url, sha, args.cache_dir)) for url, sha in PIPLITE_WHEELS]
        subprocess.run([sys.executable, "-m", "jupyter", "lite", "build", "--contents", str(contents),
                        "--lite-dir", str(lite_dir), "--output-dir", str(args.output_dir.resolve()),
                        "--piplite-wheels", *wheels], check=True, cwd=tmp)
    print(f"Built {len(IN_BROWSER)} notebooks into {args.output_dir}, with Pyodide {PYODIDE_VERSION} "
          f"({pyodide_bytes / 1e6:.1f} MB) served from it")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
