# Setup Guide

This guide gets you from a fresh checkout to a robot arm planning around obstacles in your browser.

## At a glance

- **Install** the whole course (planners, time parameterization, 3D viewer) with one `pip` command.
- **Run** the start-here demo and the test suite, so you know your setup works before chapter 01.
- **Find** your way around: chapter `NN` is `docs/NN_*.md`, `notebooks/NN_*.ipynb`, `demos/NN_*.py` and `exercises/chNN_*.py`.
- **Time:** ~10 min. **Prerequisites:** Python 3.10–3.13 and Git.

---

## Prerequisites

* Python 3.10–3.13 (OMPL has no wheels for 3.14 yet)
* `pip` and Git
* Linux (x86_64 or aarch64) or macOS 15+ (Apple Silicon or Intel). On Windows, see [Windows](#windows) below.

---

## Install (Linux and macOS)

```bash
git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git
cd arm-planning-is-not-magic
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[all]"
```

That's everything: the core libraries (numpy, scipy, TOPP-RA, Ruckig, matplotlib), the OMPL planners, and the
Meshcat browser visualizer. OMPL installs from a prebuilt `pip` wheel. On Linux x86-64 everything is a wheel; on macOS and ARM Linux,
pip builds TOPP-RA's small C extension from source, so you need a C compiler (on a Mac: `xcode-select --install`). The `-e`
(editable) flag means edits to `core/`, `planners/` and so on take effect without reinstalling.

### What the extras contain

| Extra | Installs | Needed for |
|---|---|---|
| *(none)* `pip install -e .` | numpy, scipy, toppra, ruckig, matplotlib | kinematics, collision checking, smoothing, time parameterization |
| `planning` | `ompl` | the OMPL planners (`planners/`) and every demo that plans |
| `meshcat` | `meshcat` | browser 3D visualization (demos 00, 03 and 05_planners_meshcat) |
| `all` | `planning` + `meshcat` + `pytest` | everything above plus the exercise checks (`python -m exercises check NN`): the recommended install |
| `notebooks` | Jupyter (`notebook`), `ipykernel`, `nbmake`, pinned matplotlib | running and testing the Jupyter notebooks |
| `test` / `dev` | pytest, coverage / test + all + notebooks + lint tools | contributing (see [CONTRIBUTING.md](../CONTRIBUTING.md)) |

---

## Windows

OMPL publishes no Windows wheels. Use one of these:

1. **WSL2 (recommended):** install [WSL2](https://learn.microsoft.com/windows/wsl/install) with Ubuntu, then follow
   the Linux steps above inside WSL.
2. **Docker:** see the next section.

---

## Docker (fallback)

The image includes OMPL and Meshcat. From the repo root:

```bash
cd docker
make build   # build the image
make up      # start the container
make shell   # open a shell inside it
```

`make demo` runs demos 07_plan_and_time and 05_compare_planners, `make test` runs the test suite, and `make down` stops the container. See
[docker/README.md](../docker/README.md) for display passthrough and other details.

---

## Building OMPL from source (last resort)

You only need this for a platform with no wheel and no Docker. OMPL requires a CMake build with Python bindings
enabled (`-DOMPL_BUILD_PYBINDINGS=ON`). See https://ompl.kavrakilab.org/installation.html.

---

## Verify the Install (30 seconds)

Plan one path and time-parameterize it, then confirm OMPL is there:

```bash
python demos/07_plan_and_time.py
python -c "from planners import OMPL_AVAILABLE; print('OMPL available:', OMPL_AVAILABLE)"
```

You should see the number of planned waypoints, then the trajectory duration and samples. The very first run in a
fresh environment can pause for 20–30 s while Matplotlib builds its font cache; that happens once. Demo 07 uses the
from-scratch planners, so it runs even without OMPL: if the second line says `False`, the `[planning]` extra is
missing: re-run `pip install -e ".[all]"` inside your virtual environment.

---

## Running Tests

```bash
pip install -e ".[all,test]"
pytest tests/
```

Tests marked `ompl` need the OMPL bindings. Without them, run `pytest tests/ -m "not ompl"`.

---

## Running the Demos

Each demo is numbered after the chapter it belongs to (`demos/NN_*.py` goes with `docs/NN_*.md`), so running them
in name order follows the course.

```bash
python demos/00_start_here.py           # start here: opens a browser tab (Meshcat)
python demos/02_fk_jacobian.py          # chapter 02
python demos/03_ik_goal_meshcat.py      # chapter 03, Meshcat
python demos/04_collision_checking.py   # chapter 04
python demos/05_compare_planners.py     # chapter 05
python demos/05_planners_meshcat.py     # chapter 05, Meshcat
python demos/07_plan_and_time.py        # chapter 07
python demos/07_trajectory_plots.py     # chapter 07
python demos/09_toppra_vs_ruckig.py     # chapter 09
python demos/10_tracking_controller.py  # chapter 10
```

Every demo also takes `--headless` (no browser, no plot windows), which is how CI runs them.

The Meshcat demos start a small web server for the 3D view, on port 7000 or the next free one. Meshcat makes it listen
on every network interface, not only your own machine, so on a shared or public network (a café, a conference) other
people could open the same view. Run those demos on a network you trust, or use `--headless`.

---

## Run it

```bash
python demos/00_start_here.py
```

Open the `==> Open in browser: http://127.0.0.1:…/static/` link it prints. The UR5 plans a 90° swing around a slab,
a pillar and a sphere, then plays the motion back. Add `--headless` to run it without a browser.

> [!TIP]
> **Break it.** Two quick experiments on `demos/00_start_here.py`. Predict first, then run.
>
> 1. **Run it three times** with `python demos/00_start_here.py --headless`. **Predict:** identical output each
>    time? **You should see** the same raw path every run, because the planner is seeded with `seed=1`. Its
>    waypoint count is fixed per platform: 103 with OMPL 2.0.1 on macOS arm64, 61 in the Docker image (aarch64).
>    But the number of smoothed waypoints and the trajectory duration change from run to run
>    (8.2 s, 8.6 s and 11.4 s in our runs). Shortcutting picks random pairs of waypoints, and it is not seeded.
>    Chapters 05 and 06 explain why randomness is a feature here.
> 2. **Start inside an obstacle.** Change the first joint of `Q_START` from `0.0` to `0.5`, turning the base
>    toward the slab. **Predict** what the planner does. **You should see** the demo stop at once with
>    `AssertionError: BUG: start in collision`. A planner cannot leave a point that is already inside the
>    forbidden region (chapter 01), so the planning demos check their start and goal first, and the planners
>    refuse an invalid start too.

## Check yourself

```bash
pytest tests/                    # the whole suite; tests that need OMPL are marked `ompl`
python -m exercises list         # the auto-checked exercises you will meet along the way
```

There is nothing to solve yet. If both commands run, your setup is complete. The exercises start in chapter 01,
and `python -m exercises challenge` scores your own planner against the repo's (see
[exercises/README.md](../exercises/README.md)).

---

**Previous:** [Course map](../README.md#course-map) · **Next:** [01 Configuration Space](01_configuration_space.md)
