<div align="center">

# arm-planning-is-not-magic 🦾

**Learn how a robot arm finds a collision-free motion, from joint angles to a timed trajectory,
by running, plotting and breaking every step yourself.**

[![CI](https://github.com/sshaizkhan/arm-planning-is-not-magic/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/sshaizkhan/arm-planning-is-not-magic/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/sshaizkhan/arm-planning-is-not-magic)](https://github.com/sshaizkhan/arm-planning-is-not-magic/releases)
[![Python](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12%20%7C%203.13-blue)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)
[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/sshaizkhan/arm-planning-is-not-magic/blob/master/notebooks/01_cspace_2dof.ipynb)

<!-- TODO(owner): record the hero GIF from demo 09 (Meshcat): the UR5 swinging 90° around the slab, pillar and sphere.
     ~6 s loop, ~800 px wide, keep Meshcat's dark-grey background (reads well in light and dark mode).
     Save as docs/assets/hero.gif and uncomment the line below. -->
<!-- <img src="docs/assets/hero.gif" alt="A UR5 arm planning around three obstacles in the browser" width="800"> -->

</div>

---

Motion planners feel like magic: you give MoveIt a goal, and the arm somehow gets there without hitting anything.
This repo opens the box. You build the stack **in the order it actually works** (configuration space,
inverse kinematics, collision checking, sampling-based planning, path smoothing, time parameterization) on a
simulated 6-DOF UR5. Every layer has a short explainer, a notebook or demo you can run, and exercises.

**Who it's for:** you've used (or want to use) MoveIt/OMPL and want to know *what they actually do*.
You need Python 3.10–3.13 and comfort with NumPy and vectors. No ROS, no robot, no GPU.
**It is not** a MoveIt replacement, a ROS tutorial, or a production planner.

## Quickstart (Linux & macOS 15+, about 1 minute)

```bash
git clone https://github.com/sshaizkhan/arm-planning-is-not-magic.git && cd arm-planning-is-not-magic
python3 --version                  # needs 3.10–3.13 (stock macOS python3 is 3.9: brew install python@3.12)
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[all]"            # core + OMPL planners + Meshcat viewer, all prebuilt wheels
python demos/09_meshcat_collision_planning.py
```

Open the `==> Open in browser: http://127.0.0.1:…/static/` link the demo prints. You'll watch the arm plan
and execute a 90° move around three obstacles.

<details>
<summary><b>Windows, Docker, or other install options</b></summary>

OMPL publishes no Windows wheels, and its macOS wheels need macOS 15 or newer. On Windows, use
[WSL2](https://learn.microsoft.com/windows/wsl/install) (Ubuntu) and follow the Linux steps. On older macOS, or
anywhere without a wheel, use the Docker image (`cd docker && make build && make up && make shell`).
[docs/00_setup.md](docs/00_setup.md) explains every install extra and the Docker workflow.
</details>

### Your first plan, step by step

```python
import numpy as np

from core.collision_manager import ShapeCollisionManager, Sphere
from core.path_smoothing import shortcut_smoothing
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import OMPLPlanner

np.random.seed(1)  # shortcutting is randomized; seed it for a repeatable run

# 1. A UR5 and a sphere it must reach around
robot = UR5RobotModel()
robot.set_collision_manager(ShapeCollisionManager(robot, [Sphere(center=[0.5, 0.42, 0.45], radius=0.08)]))
space = JointStateSpace(robot)  # configuration space: 6 joint angles

# 2. Plan in C-space with OMPL's RRT-Connect
q_start = np.array([0.0, -1.2, 1.2, -1.57, -1.57, 0.0])
q_goal = np.array([1.2, -1.2, 1.2, -1.57, -1.57, 0.0])
raw = OMPLPlanner(space, "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=2.0)

# 3. Post-process: shortcut the zig-zag down to a few waypoints
short = shortcut_smoothing(raw, collision_check=lambda q: not space.is_valid(q), max_iterations=500)

# 4. Add time: TOPP-RA under velocity/acceleration limits
toppra = ToppraTimeParameterizer(v_max=np.full(6, 1.0), a_max=np.full(6, 2.0))
for name, path in [("raw RRT-Connect", raw), ("shortcut", short)]:
    t, _ = toppra.compute(path)
    length = sum(np.linalg.norm(b - a) for a, b in zip(path, path[1:]))
    print(f"{name:16s} {len(path):3d} waypoints  {length:5.2f} rad  ->  {t[-1]:5.2f} s")
```

With those seeds you should see (OMPL 2.0.1; other versions or platforms may differ slightly):

```text
raw RRT-Connect   42 waypoints   7.84 rad  ->  19.00 s
shortcut           3 waypoints   7.47 rad  ->   5.20 s
```

Almost the same length, **almost 4× faster** to execute. The raw planner output is a zig-zag of 42 waypoints, and this
TOPP-RA wrapper brings the arm to a full stop at each one, so every corner costs time. Shortcutting replaces it
with 3 waypoints. Change the seeds and the numbers change, because sampling planners are random. *Why* the raw
path looks like that, how to smooth it without hitting anything, and why the arm needs time parameterization at
all is what this repo teaches.
<!-- TODO(#43): once TOPP-RA runs over a smoothed curve instead of stopping at every waypoint, re-run this example and update the output and this paragraph. -->

## What you'll learn

- [ ] Why planning happens in **configuration space**, and why a round obstacle turns into a strange shape there
- [ ] Why **inverse kinematics** gives you *goals*, not *paths*, and why one pose has several arm shapes
- [ ] How **collision checking** works (capsules versus boxes, spheres and cylinders) and why it dominates planning time
- [ ] How **RRT** explores space (you build it from scratch in 2D), and how RRT-Connect, RRT\* and PRM differ (run through OMPL on the 6-DOF arm)
- [ ] Why raw planner paths are jagged, and how **shortcutting and splines** fix them
- [ ] The difference between a **path** and a **trajectory**, and how **TOPP-RA** and **Ruckig** add time
- [ ] What happens after planning: **controllers, feedforward, and why execution fails**

## The pipeline

```mermaid
flowchart LR
    A["Goal pose"] -->|"IK (ch. 2)"| B["Goal joints"]
    B --> C["Sampling planner<br/>RRT / PRM (ch. 4)"]
    D["Collision checker (ch. 3)"] -.->|"is q valid?"| C
    C -->|"jagged path"| E["Smoothing (ch. 5)"]
    E -->|"geometric path q(s)"| F["Time parameterization<br/>TOPP-RA / Ruckig (ch. 6-8)"]
    F -->|"trajectory q(t)"| G["Controller (ch. 9)"]
```

Everything before the trajectory lives in **configuration space** (chapter 1): one point is the whole arm.

## Course map

Read the chapters in this order. Each ends with exercises: do them before moving on.

| # | Chapter | Read | Run | See it |
|---|---|---|---|---|
| 0 | Setup | [00_setup](docs/00_setup.md) | | |
| 1 | Configuration space | [01_configuration_space](docs/01_configuration_space.md) | [01_cspace_2dof.ipynb](notebooks/01_cspace_2dof.ipynb) | |
| 2 | IK is not planning | [02_ik_vs_planning](docs/02_ik_vs_planning.md) | [02_ik_solutions.ipynb](notebooks/02_ik_solutions.ipynb) | |
| 3 | Collision checking | [03_collision_checking](docs/03_collision_checking.md) | | [demo 04](demos/04_collision_demo.py), [demo 09](demos/09_meshcat_collision_planning.py) |
| 4 | Sampling-based planning | [04_sampling_based_planning](docs/04_sampling_based_planning.md) | [03_rrt_step_by_step.ipynb](notebooks/03_rrt_step_by_step.ipynb) | [demo 03](demos/03_compare_planners.py), [demo 10](demos/10_meshcat_multi_planner.py) |
| 5 | Path smoothing | [11_path_smoothing](docs/11_path_smoothing.md) | | [demo 09](demos/09_meshcat_collision_planning.py) |
| 6 | Path vs trajectory | [05_path_vs_trajectory](docs/05_path_vs_trajectory.md) | [04_timing_comparison.ipynb](notebooks/04_timing_comparison.ipynb) | [demo 01](demos/01_plan_and_time.py) |
| 7 | TOPP-RA | [06_toppra](docs/06_toppra.md) | [04_timing_comparison.ipynb](notebooks/04_timing_comparison.ipynb) | [demo 02](demos/02_toppra_vs_ruckig.py) |
| 8 | Ruckig vs TOPP-RA | [07_ruckig_vs_toppra](docs/07_ruckig_vs_toppra.md) | [04_timing_comparison.ipynb](notebooks/04_timing_comparison.ipynb) | [demo 02](demos/02_toppra_vs_ruckig.py) |
| 9 | Controllers & execution | [10_controllers_and_execution](docs/10_controllers_and_execution.md) | | |
| A | Appendix: Ceres & trajectory optimization | [08_ceres_and_trajectory_optimization](docs/08_ceres_and_trajectory_optimization.md) | | |
| B | Appendix: Seidel & linear programming | [09_siedel_and_linear_programming](docs/09_siedel_and_linear_programming.md) | | |

<!-- TODO(#38): once docs/notebooks/demos share one numbering (and 09_siedel is renamed), make file names match the # column. -->

> [!NOTE]
> The doc file numbers are older than this order. Path smoothing (`11_…`) is read fifth, right after
> planning; renumbering is tracked in [#38](https://github.com/sshaizkhan/arm-planning-is-not-magic/issues/38).
> The IK chapter uses the OPW solver, which is only an approximation for the UR5 (it has no spherical
> wrist); the notebook shows the residuals honestly, and an exact UR solver is tracked in
> [#33](https://github.com/sshaizkhan/arm-planning-is-not-magic/issues/33).

## Demos

All demos run from the repo root after `pip install -e ".[all]"`. Demos 01–05 print or plot. Demos 08–10
open a 3D view in your browser (Meshcat).

| Demo | What you'll see |
|---|---|
| [01_plan_and_time](demos/01_plan_and_time.py) | The whole pipeline in one short script: plan, time-parameterize, print the result |
| [02_toppra_vs_ruckig](demos/02_toppra_vs_ruckig.py) | Position, velocity, acceleration and jerk plots, TOPP-RA versus Ruckig |
| [03_compare_planners](demos/03_compare_planners.py) | Six OMPL planners benchmarked over 10 runs each, with median and spread (`--runs`, `--parameterizer ruckig`) |
| [04_collision_demo](demos/04_collision_demo.py) | Boxes, spheres and cylinders placed near the path, plus a log of every collision the planner hit |
| [05_visualization_demo](demos/05_visualization_demo.py) | Matplotlib tour: joint profiles, 3D end-effector path, phase portraits, stick-figure arm |
| [08_meshcat_visualization](demos/08_meshcat_visualization.py) | Browser 3D, one Enter key-press per step: an IK goal, a plan around two obstacles, playback with an end-effector trail |
| [**09_meshcat_collision_planning**](demos/09_meshcat_collision_planning.py) | **Start here.** The arm swings 90° around three obstacles |
| [10_meshcat_multi_planner](demos/10_meshcat_multi_planner.py) | Several planners' paths overlaid in one scene (`--planners`, `--execute` to animate) |
| [06_pybullet_visualization](demos/06_pybullet_visualization.py), [07_multi_planner_visualization](demos/07_multi_planner_visualization.py) | PyBullet versions of 08 and 10. Needs `pip install -e ".[pybullet]"`, which compiles from source on platforms without a wheel |

<!-- TODO(#43): durations printed by demos 01/09/10 are long because TOPP-RA currently stops at every waypoint; revisit wording once the smooth-path pipeline lands. -->

## Notebooks

Click a badge to run a notebook in Google Colab, or run them locally:

```bash
pip install -e ".[notebooks]" notebook
jupyter notebook notebooks/       # or run them all headless: python -m pytest --nbmake notebooks/
```

| Notebook | What you do | |
|---|---|---|
| [01_cspace_2dof](notebooks/01_cspace_2dof.ipynb) | Sweep a 2-link arm's C-space and watch a round obstacle become a curved forbidden region | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/sshaizkhan/arm-planning-is-not-magic/blob/master/notebooks/01_cspace_2dof.ipynb) |
| [02_ik_solutions](notebooks/02_ik_solutions.ipynb) | Ask IK for one pose, get several arm shapes back, and check how close each really gets | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/sshaizkhan/arm-planning-is-not-magic/blob/master/notebooks/02_ik_solutions.ipynb) |
| [03_rrt_step_by_step](notebooks/03_rrt_step_by_step.ipynb) | Build RRT from scratch and watch the tree grow under different seeds | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/sshaizkhan/arm-planning-is-not-magic/blob/master/notebooks/03_rrt_step_by_step.ipynb) |
| [04_timing_comparison](notebooks/04_timing_comparison.ipynb) | Time the same path with TOPP-RA and Ruckig and compare the profiles | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/sshaizkhan/arm-planning-is-not-magic/blob/master/notebooks/04_timing_comparison.ipynb) |

## Where things live

| Folder | What's inside |
|---|---|
| [`docs/`](docs) | The explainers (the course text). Start here. |
| [`notebooks/`](notebooks) | Hands-on, plot-heavy versions of chapters 1, 2, 4 and 6–8 |
| [`demos/`](demos) | Runnable end-to-end scripts (see the table above) |
| [`core/`](core) | Robot model and kinematics, C-space, collision checking, path smoothing |
| [`planners/`](planners) | One table-driven wrapper around OMPL's sampling-based planners |
| [`parameterization/`](parameterization) | TOPP-RA and Ruckig: path to trajectory |
| [`visualization/`](visualization) | Matplotlib plots, Meshcat and PyBullet viewers |
| [`robots/ur5/`](robots/ur5) | The UR5 URDF everything is modelled on |
| [`tests/`](tests) | pytest suite (OMPL-dependent tests are marked `ompl`) |

## Run the tests

```bash
pip install -e ".[all,test]"
pytest tests/                  # everything
pytest tests/ -m "not ompl"    # skip the tests that need OMPL
```

## Contributing

Found a confusing explanation, a wrong claim, or a bug? Please [open an issue](https://github.com/sshaizkhan/arm-planning-is-not-magic/issues/new/choose).
Teaching fixes are as welcome as code. See [CONTRIBUTING.md](CONTRIBUTING.md) for setup, style, and how to add a
planner, a collision shape or a chapter. Look for [`good first issue`](https://github.com/sshaizkhan/arm-planning-is-not-magic/labels/good%20first%20issue).
Everyone taking part is expected to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## Further reading

- S. M. LaValle, [*Planning Algorithms*](http://lavalle.pl/planning/) (free online book)
- K. M. Lynch & F. C. Park, [*Modern Robotics*](https://hades.mech.northwestern.edu/index.php/Modern_Robotics) (free book and videos)
- L. E. Kavraki et al., [Probabilistic roadmaps for path planning in high-dimensional configuration spaces](https://doi.org/10.1109/70.508439), 1996 (PRM)
- J. J. Kuffner & S. M. LaValle, [RRT-Connect: an efficient approach to single-query path planning](https://doi.org/10.1109/ROBOT.2000.844730), 2000
- S. Karaman & E. Frazzoli, [Sampling-based algorithms for optimal motion planning](https://arxiv.org/abs/1105.1186), 2011 (RRT\*)
- H. Pham & Q.-C. Pham, [A new approach to time-optimal path parameterization based on reachability analysis](https://arxiv.org/abs/1707.07239), 2018 (TOPP-RA)
- L. Berscheid & T. Kröger, [Jerk-limited real-time trajectory generation with arbitrary target states](https://arxiv.org/abs/2105.04830), 2021 (Ruckig)
- Libraries used here: [OMPL](https://ompl.kavrakilab.org/), [toppra](https://github.com/hungpham2511/toppra), [Ruckig](https://github.com/pantor/ruckig), [Meshcat](https://github.com/meshcat-dev/meshcat-python). The production stack this demystifies: [MoveIt](https://moveit.ai/)

## Cite

If you use this material in teaching or research, please cite it. GitHub's **Cite this repository** button
(from [CITATION.cff](CITATION.cff)) gives APA and BibTeX.

## License

[MIT](LICENSE): use it, break it, teach with it.
