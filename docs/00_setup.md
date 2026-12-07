# Setup Guide

This guide gets you from a fresh checkout to running all demos.

---

## Prerequisites

* Python 3.10–3.13 (OMPL has no wheels for 3.14 yet)
* `pip` and Git
* Linux (x86_64 or aarch64) or macOS 15+ (Apple Silicon or Intel). On Windows, see [Windows](#windows) below.

---

## Install (Linux and macOS)

```bash
git clone https://github.com/sshaizkhan/arm-planning-is-not-magic.git
cd arm-planning-is-not-magic
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[all]"
```

That's everything: the core libraries (numpy, scipy, TOPP-RA, Ruckig, matplotlib), the OMPL planners, and the
Meshcat browser visualizer. OMPL installs from a prebuilt `pip` wheel, so nothing is compiled. The `-e`
(editable) flag means edits to `core/`, `planners/` and so on take effect without reinstalling.

### What the extras contain

| Extra | Installs | Needed for |
|---|---|---|
| *(none)* `pip install -e .` | numpy, scipy, toppra, ruckig, matplotlib | kinematics, collision checking, smoothing, time parameterization |
| `planning` | `ompl` | the OMPL planners (`planners/`) and every demo that plans |
| `meshcat` | `meshcat`, `yourdfpy` | browser 3D visualization (demos 08–10) |
| `all` | `planning` + `meshcat` | everything above, which is the recommended install |
| `pybullet` | `pybullet` | demos 06–07 only (see below) |
| `notebooks` | `ipykernel`, `nbmake`, pinned matplotlib | running and testing the Jupyter notebooks |
| `test` / `dev` | pytest, coverage / test + all + notebooks + lint tools | contributing (see [CONTRIBUTING.md](../CONTRIBUTING.md)) |

### PyBullet (optional)

Only demos `06_pybullet_visualization.py` and `07_multi_planner_visualization.py` use PyBullet. It is left out
of `all` because PyBullet only ships wheels for some platforms and Python versions; elsewhere `pip` compiles it
from source, which needs a C++ compiler and takes several minutes. To install it:

```bash
pip install -e ".[pybullet]"
```

---

## Windows

OMPL publishes no Windows wheels. Use one of these:

1. **WSL2 (recommended):** install [WSL2](https://learn.microsoft.com/windows/wsl/install) with Ubuntu, then follow
   the Linux steps above inside WSL.
2. **Docker:** see the next section.

---

## Docker (fallback)

The image includes OMPL, Meshcat and PyBullet. From the repo root:

```bash
cd docker
make build   # build the image
make up      # start the container
make shell   # open a shell inside it
```

`make demo` runs demos 01 and 03, `make test` runs the test suite, and `make down` stops the container. See
[docker/README.md](../docker/README.md) for display passthrough and other details.

---

## Building OMPL from source (last resort)

You only need this for a platform with no wheel and no Docker. OMPL requires a CMake build with Python bindings
enabled (`-DOMPL_BUILD_PYBINDINGS=ON`). See https://ompl.kavrakilab.org/installation.html.

---

## Verify the Install (30 seconds)

Plan one path and time-parameterize it:

```bash
python demos/01_plan_and_time.py
```

You should see the number of planned waypoints, then the trajectory duration and samples. If you see
`ModuleNotFoundError: No module named 'ompl'`, the `[planning]` extra is missing: re-run
`pip install -e ".[all]"` inside your virtual environment.

---

## Running Tests

```bash
pip install -e ".[all,test]"
pytest tests/
```

Tests marked `ompl` need the OMPL bindings. Without them, run `pytest tests/ -m "not ompl"`.

---

## Running the Demos

Demos are numbered to be read and run in order. Each builds on concepts from the previous one.

```bash
python demos/01_plan_and_time.py
python demos/02_toppra_vs_ruckig.py
python demos/03_compare_planners.py
python demos/04_collision_demo.py
python demos/05_visualization_demo.py
python demos/06_pybullet_visualization.py      # requires [pybullet]
python demos/07_multi_planner_visualization.py # requires [pybullet]
python demos/08_meshcat_visualization.py       # opens a browser tab (Meshcat)
python demos/09_meshcat_collision_planning.py
python demos/10_meshcat_multi_planner.py
```

Start with `01` and work forward. The concepts compound.
