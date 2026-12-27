# Setup Guide

This guide gets you from a fresh checkout to a robot arm planning around obstacles in your browser.

## At a glance

- **Install** the whole course (planners, time parameterization, 3D viewer) with one `pip` command.
- **Run** the start-here demo and the test suite, so you know your setup works before chapter 01.
- **Find** your way around: chapter `NN` is `docs/NN_*.md`, `notebooks/NN_*.ipynb`, `demos/NN_*.py` and `exercises/chNN_*.py`.
- **Time:** ~10 min. **Prerequisites:** Python 3.10–3.13 and Git.

[Watch the 31-second clip](https://autonomics-labs.github.io/arm-planning-videos/#00-start-here): *Start here: plan, smooth, time, execute*, narrated, with captions.

---

## Prerequisites

* Python 3.10–3.13: the versions CI tests. On 3.14, which CI doesn't test, OMPL has no wheels yet, so
  `pip install -e ".[all]"` installs everything else and the course uses its own NumPy planners (chapter 05's OMPL
  comparisons and the README Quickstart, which call OMPL, need 3.10–3.13).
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
3D browser viewer (viser). OMPL installs from a prebuilt `pip` wheel. On Linux x86-64 everything is a wheel; on macOS and ARM Linux,
pip builds TOPP-RA's small C extension from source, so you need a C compiler (on a Mac: `xcode-select --install`). The `-e`
(editable) flag means edits to `core/`, `planners/` and so on take effect without reinstalling.

### What the extras contain

| Extra | Installs | Needed for |
|---|---|---|
| *(none)* `pip install -e .` | numpy, scipy, toppra, ruckig, matplotlib | kinematics, collision checking, smoothing, time parameterization |
| `planning` | `ompl` | the OMPL planners (`planners/`) and every demo that plans |
| `viser` | `viser[urdf]` | the 3D browser viewer (demos 00, 03 and 05_planners_3d) |
| `all` | `planning` + `viser` + `pytest` | everything above plus the exercise checks (`python -m exercises check NN`): the recommended install |
| `notebooks` | Jupyter (`notebook`), `ipykernel`, `nbmake`, pinned matplotlib | running and testing the Jupyter notebooks |
| `test` / `dev` | pytest, coverage / test + all + notebooks + lint tools | contributing (see [CONTRIBUTING.md](../CONTRIBUTING.md)) |

---

## Windows

OMPL publishes no Windows wheels, so on Windows the course runs in Linux. Use one of these:

1. **WSL2 (recommended):** Ubuntu inside Windows, below.
2. **Docker:** see [the next section](#docker-fallback).

### WSL2, step by step

Ubuntu in WSL2 has its own Python. The course doesn't use a Python you installed on Windows, or VS Code's.

1. **In PowerShell, run as administrator** (once), then restart Windows:

    ```powershell
    wsl --install
    ```

    It installs WSL2 and Ubuntu ([Microsoft's guide](https://learn.microsoft.com/windows/wsl/install) covers the
    options).

2. Open **Ubuntu** from the Start menu and create your Linux user name and password when it asks. **Every command
    from here on runs in that Ubuntu window**, not in PowerShell.

3. **In Ubuntu**, add what Ubuntu leaves out: its Python has no `venv` module, so step 4's `python3 -m venv` would
    fail with "ensurepip is not available".

    ```bash
    sudo apt update && sudo apt install -y python3-venv git
    ```

    On a Windows PC with an ARM processor, add `build-essential python3-dev` to that line: pip builds TOPP-RA from
    source there.

4. **In Ubuntu**, the [Linux steps above](#install-linux-and-macos), unchanged. Ubuntu 22.04 and 24.04 (Python 3.10
    and 3.12) both work.

A demo's 3D viewer is a web page: open the URL it prints (`http://localhost:8080`) in your Windows browser.
WSL2 forwards it.

---

## Docker (fallback)

Use it on Windows without WSL2, on macOS older than 15 (OMPL's macOS wheels need 15 or newer), or anywhere else pip
finds no wheel. The image includes OMPL and the 3D viewer. Install [Docker Desktop](https://docs.docker.com/get-docker/)
(on Linux, Docker Engine), then from the repo root, in any terminal (PowerShell too):

```bash
cd docker
docker compose build                    # build the image (once)
docker compose up -d                    # start the container
docker compose exec arm-planning bash   # open a shell inside it
```

In that shell, run everything as without Docker, e.g. `python3 demos/00_start_here.py`. **The 3D viewer:** it listens on
port 8080, which docker-compose publishes on your computer: open the URL the demo prints, http://localhost:8080. `docker compose down` stops the container.

On Linux and macOS, [`docker/Makefile`](../docker/Makefile) wraps these as `make build`, `make up`, `make shell` and
`make down`. `make demo` (demos 07_plan_and_time and 05_compare_planners) and `make test` (the test suite) each run in
a throwaway container. See [docker/README.md](../docker/README.md) for display passthrough and other details.

---

## Building OMPL from source (last resort)

You only need this for a platform with no wheel and no Docker. OMPL requires a CMake build with Python bindings
enabled (`-DOMPL_BUILD_PYBINDINGS=ON`). See https://ompl.kavrakilab.org/installation.html.

---

## Running the Demos

Each demo is numbered after its chapter; the [course map](../README.md#course-map) lists them all. Every demo
takes `--headless` (no browser, no plot windows), which is how CI runs them.

The 3D demos (00, 03 and 05_planners_3d) start a small web server for the 3D view, on port 8080 or the next free
one, and print its address. It listens on this machine only (`127.0.0.1`). To open it from another machine, set
`VISER_HOST=0.0.0.0` before the demo, and only on a network you trust (not a café or a conference): anyone on it
could open the same view.

---

## Run it

```bash
python demos/00_start_here.py
```

Open the `==> Open in browser: http://localhost:8080` link it prints. The UR5 plans a 90° swing around a slab,
a pillar and a sphere, then plays the motion back. That is a harder scene than the one-sphere example on the
[home page](../README.md#your-first-plan-step-by-step), so its numbers differ from that example's. Add `--headless` to run it without a browser. The very first run
in a fresh environment can pause for 20–30 s while Matplotlib builds its font cache; that happens once.

> [!TIP]
> **Break it.** Two quick experiments on `demos/00_start_here.py`. Predict first, then run.
>
> 1. **Run it three times** with `python demos/00_start_here.py --headless`. **Predict:** identical output each
>    time? **You should see** the same `Raw path: … waypoints` line every run, because the planner is seeded with
>    `seed=1` (the count itself depends on your OS and CPU). But the `Trajectory: … s` duration changes from run to
>    run, by up to a few seconds. Shortcutting picks random pairs of waypoints, and it is not seeded.
>    Chapters 05 and 06 explain why randomness is a feature here.
> 2. **Start inside an obstacle.** Change the first joint of `Q_START` from `0.0` to `0.5`, turning the base
>    toward the slab. **Predict** what the planner does. **You should see** the demo stop at once with
>    `AssertionError: BUG: start in collision`. A planner cannot leave a point that is already inside the
>    forbidden region (chapter 01), so the planning demos check their start and goal first, and the planners
>    refuse an invalid start too.

## Check yourself

```bash
python -c "from planners import OMPL_AVAILABLE; print('OMPL available:', OMPL_AVAILABLE)"
pytest tests/                    # the whole suite; without OMPL: pytest tests/ -m "not ompl"
python -m exercises list         # the auto-checked exercises you will meet along the way
```

If the first line says `False`, the `[planning]` extra is missing: re-run `pip install -e ".[all]"` inside your
virtual environment. There is nothing to solve yet. If all three commands run, your setup is complete. The
exercises start in chapter 01, and `python -m exercises challenge` scores your own planner against the repo's (see
[exercises/README.md](../exercises/README.md)).

---

**Previous:** [Course map](../README.md#course-map) · **Next:** [01 Configuration Space](01_configuration_space.md)
