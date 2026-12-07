<div align="center">

# arm-planning-is-not-magic 🦾

**Learn how a robot arm finds a collision-free motion, from joint angles to a timed trajectory,
by running, plotting and breaking every step yourself.**

[![CI](https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/autonomics-labs/arm-planning-is-not-magic)](https://github.com/autonomics-labs/arm-planning-is-not-magic/releases)
[![Python](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12%20%7C%203.13-blue)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)
[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb)

<img src="docs/assets/hero.gif" width="800"
     alt="Animation captured from demos/00_start_here.py in the Meshcat browser viewer: a blue-and-grey UR5 arm starts beside a red slab, lifts its forearm up and over the slab and an orange pillar, and lowers to the goal on the other side, following its planned path drawn as a thin orange line.">

<sub>The start-here demo, captured from Meshcat: the UR5 plans, smooths and times a 90° swing around three obstacles.</sub>

</div>

---

Motion planners feel like magic: you give MoveIt a goal, and the arm somehow gets there without hitting anything.
This repo opens the box. You build the stack **in the order it actually works** (configuration space,
inverse kinematics, collision checking, sampling-based planning, path smoothing, time parameterization) on a
simulated 6-DOF UR5. Every chapter has a short explainer with real figures, a notebook or demo you can run, a
"Break it" experiment where you change one thing and predict what happens, and exercises that check themselves.

**Who it's for:** you've used (or want to use) MoveIt/OMPL and want to know *what they actually do*.
You need Python 3.10–3.13 and comfort with NumPy and vectors. No ROS, no robot, no GPU.
**It is not** a MoveIt replacement, a ROS tutorial, or a production planner.

## Quickstart (Linux & macOS 15+, about 1 minute)

```bash
git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git && cd arm-planning-is-not-magic
python3 --version                  # needs 3.10–3.13 (stock macOS python3 is 3.9: brew install python@3.12)
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[all]"            # core + OMPL planners + Meshcat viewer, all prebuilt wheels
python demos/00_start_here.py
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

## What you'll see

Every picture is a real capture of this repo running (regenerate them with `python tools/capture_readme_media.py`).

| | |
|:---:|:---:|
| [<img src="docs/assets/start_here_meshcat.png" width="400" alt="Meshcat view of the UR5 mid-motion, arm raised over a red slab, with its planned path drawn as an orange line">](demos/00_start_here.py)<br>**3D in your browser:** demo 00 mid-motion ([chapter 06](docs/06_path_smoothing.md)) | [<img src="docs/assets/planners_meshcat.png" width="400" alt="Meshcat view of the UR5 and a blue sphere obstacle, with four colored end-effector paths from RRT-Connect, RRT*, KPIECE1 and BKPIECE1">](demos/05_planners_meshcat.py)<br>**Four planners, one problem:** demo 05 overlays their paths ([chapter 05](docs/05_sampling_based_planning.md)) |
| [<img src="docs/figures/01_cspace_2link_twin.png" width="400" alt="Left: a 2-link arm and two disks in the workspace. Right: the same scene in configuration space, where the disks become curved forbidden bands">](docs/01_configuration_space.md)<br>**A disk becomes a curved band** in C-space ([chapter 01](docs/01_configuration_space.md)) | [<img src="docs/figures/05_sampling_planners.png" width="400" alt="Four panels: RRT, RRT-Connect, RRT* and PRM search trees on the same 2-joint C-space, each with its path, length and collision-check count">](docs/05_sampling_based_planning.md)<br>**Watch the trees grow:** RRT, RRT-Connect, RRT\*, PRM from scratch ([chapter 05](docs/05_sampling_based_planning.md)) |
| [<img src="docs/assets/compare_planners.png" width="400" alt="Terminal output: a table comparing from-scratch and OMPL planners by success rate, planning time, path length, waypoints and trajectory duration">](demos/05_compare_planners.py)<br>**Benchmarks you can rerun:** `python demos/05_compare_planners.py` ([chapter 05](docs/05_sampling_based_planning.md)) | [<img src="docs/assets/exercises_check.png" width="400" alt="Terminal output: an exercise check that first fails with the hint 'The step must be exactly step long' and then passes all six checks">](exercises/README.md)<br>**Exercises that answer back:** `python -m exercises check 05` ([exercises](exercises/README.md)) |
| [<img src="docs/assets/tracking_controller.png" width="400" alt="Two plots of joint tracking error over time: about 0.03 degrees with feedforward, up to 0.56 degrees without">](demos/10_tracking_controller.py)<br>**Break it and measure:** feedforward on vs off ([chapter 10](docs/10_controllers_and_execution.md)) | [<img src="docs/figures/08_toppra_phase_profile.png" width="400" alt="Left: TOPP-RA's path speed along a path, timed as one smooth curve versus stopping at each waypoint. Right: the resulting joint velocities staying inside the plus and minus v_max lines">](docs/08_toppra.md)<br>**Time-optimal timing, visualized:** TOPP-RA ([chapter 08](docs/08_toppra.md)) |

## Your first plan, step by step

```python
import numpy as np

from core.collision_manager import ShapeCollisionManager, Sphere
from core.path_smoothing import shortcut_smoothing, smooth_path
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

# 3. Post-process: shortcut the zig-zag, then fit a smooth curve that is
#    re-checked against collisions and joint limits
in_collision = lambda q: not space.is_valid(q)
short = shortcut_smoothing(raw, collision_check=in_collision, max_iterations=500)
curve = smooth_path(short, collision_check=in_collision, shortcut_iterations=0,
                    joint_limits=robot.joint_limits())

# 4. Add time: TOPP-RA under velocity/acceleration limits, two ways
limits = dict(v_max=np.full(6, 1.0), a_max=np.full(6, 2.0))
stop = ToppraTimeParameterizer(**limits, mode="stop_at_waypoints")  # full stop at each waypoint
smooth = ToppraTimeParameterizer(**limits)                          # default: one smooth curve
print(f"{'':15s} {'waypoints':>9s} {'length':>9s} {'stop at each':>13s} {'one curve':>10s}")
for name, path in [("raw RRT-Connect", raw), ("shortcut", short), ("smooth_path", curve)]:
    length = sum(np.linalg.norm(b - a) for a, b in zip(path, path[1:]))
    t_stop, t_smooth = stop.compute(path)[0][-1], smooth.compute(path)[0][-1]
    print(f"{name:15s} {len(path):9d} {length:5.2f} rad {t_stop:11.2f} s {t_smooth:8.2f} s")
```

With those seeds you should see (OMPL 2.0.1; other versions or platforms may differ slightly):

```text
                waypoints    length  stop at each  one curve
raw RRT-Connect        41  7.80 rad       23.62 s     8.01 s
shortcut                3  5.10 rad        5.53 s     5.57 s
smooth_path           100  5.20 rad       28.93 s     5.54 s
```

Read the right-hand columns first. The same geometry takes **23.6 s** if the arm stops at each of the raw path's 41
waypoints, but **8.0 s** if TOPP-RA times it as one smooth curve, which is the default. Waypoints are geometry, not
places to stop. Shortcutting then removes the detours, leaving 3 waypoints. `smooth_path` rounds the remaining corner
and re-checks the curve against obstacles and joint limits. Its 100 samples would mean 100 stops (28.9 s), but as one
curve they take 5.5 s, **4× faster than the raw path**. Change the seeds and the numbers change, because sampling
planners are random. *Why* the raw path looks like that, how to smooth it without hitting anything, and why the arm
needs time parameterization at all is what this repo teaches.

## What you'll learn

- [ ] Why planning happens in **configuration space**, and why a round obstacle turns into a strange shape there (ch. 01)
- [ ] How **forward kinematics** turns joint angles into a pose (homogeneous transforms, the URDF chain), and what the **Jacobian** and **singularities** are (ch. 02)
- [ ] Why **inverse kinematics** gives you *goals*, not *paths*, and why one pose has up to eight arm shapes (ch. 03)
- [ ] How **collision checking** works (capsules against boxes, spheres, cylinders, the floor and the arm itself) and why it dominates planning time (ch. 04)
- [ ] How **RRT, RRT-Connect, RRT\* and PRM** explore space, built from scratch in NumPy and compared with OMPL (ch. 05)
- [ ] Why raw planner paths are jagged, and how **shortcutting and collision-checked curves** fix them (ch. 06)
- [ ] The difference between a **path** and a **trajectory**, and how **TOPP-RA** and **Ruckig** add time (ch. 07–09)
- [ ] What happens after planning: **feedback, feedforward, latency, and why execution fails** (ch. 10)

## The pipeline

```mermaid
flowchart LR
    A["Goal pose"] -->|"IK (ch. 03)"| B["Goal joints"]
    B --> C["Sampling planner<br/>RRT / PRM (ch. 05)"]
    D["Collision checker (ch. 04)<br/>uses FK (ch. 02)"] -.->|"is q valid?"| C
    C -->|"jagged path"| E["Smoothing (ch. 06)"]
    E -->|"geometric path q(s)"| F["Time parameterization<br/>TOPP-RA / Ruckig (ch. 07-09)"]
    F -->|"trajectory q(t)"| G["Controller (ch. 10)"]
```

Everything before the trajectory lives in **configuration space** (chapter 01): one point is the whole arm.

## Course map

Read the chapters in order. Every file is named after its chapter: chapter `NN` is `docs/NN_*.md`,
`notebooks/NN_*.ipynb`, `demos/NN_*.py` and `exercises/chNN_*.py`. The whole path takes about 7 hours. Times
include running the notebook or demo.

| # | Chapter | Time | Read | Run | See it |
|---|---|---|---|---|---|
| 00 | Setup | ~10 min | [00_setup](docs/00_setup.md) | | [00_start_here](demos/00_start_here.py) |
| 01 | Configuration space | ~40 min | [01_configuration_space](docs/01_configuration_space.md) | [01_configuration_space.ipynb](notebooks/01_configuration_space.ipynb) | |
| 02 | Forward kinematics & the Jacobian | ~45 min | [02_forward_kinematics](docs/02_forward_kinematics.md) | [02_forward_kinematics.ipynb](notebooks/02_forward_kinematics.ipynb) | |
| 03 | IK is not planning | ~35 min | [03_ik_vs_planning](docs/03_ik_vs_planning.md) | [03_ik_solutions.ipynb](notebooks/03_ik_solutions.ipynb) | [03_ik_goal_meshcat](demos/03_ik_goal_meshcat.py) |
| 04 | Collision checking | ~30 min | [04_collision_checking](docs/04_collision_checking.md) | | [04_collision_checking](demos/04_collision_checking.py) |
| 05 | Sampling-based planning | ~45 min | [05_sampling_based_planning](docs/05_sampling_based_planning.md) | [05_rrt_step_by_step.ipynb](notebooks/05_rrt_step_by_step.ipynb) | [05_compare_planners](demos/05_compare_planners.py), [05_planners_meshcat](demos/05_planners_meshcat.py) |
| 06 | Path smoothing | ~35 min | [06_path_smoothing](docs/06_path_smoothing.md) | | [00_start_here](demos/00_start_here.py) |
| 07 | Path vs trajectory | ~35 min | [07_path_vs_trajectory](docs/07_path_vs_trajectory.md) | | [07_plan_and_time](demos/07_plan_and_time.py), [07_trajectory_plots](demos/07_trajectory_plots.py) |
| 08 | TOPP-RA | ~50 min | [08_toppra](docs/08_toppra.md) | [08_timing_comparison.ipynb](notebooks/08_timing_comparison.ipynb) | |
| 09 | Ruckig vs TOPP-RA | ~35 min | [09_ruckig_vs_toppra](docs/09_ruckig_vs_toppra.md) | | [09_toppra_vs_ruckig](demos/09_toppra_vs_ruckig.py) |
| 10 | Controllers & execution | ~25 min | [10_controllers_and_execution](docs/10_controllers_and_execution.md) | | [10_tracking_controller](demos/10_tracking_controller.py) |
| A1 | Appendix: Ceres & trajectory optimization | ~25 min | [A1_ceres_and_trajectory_optimization](docs/A1_ceres_and_trajectory_optimization.md) | | |
| A2 | Appendix: Seidel & linear programming | ~20 min | [A2_seidel_and_linear_programming](docs/A2_seidel_and_linear_programming.md) | | |

> [!NOTE]
> The IK chapter uses an exact, closed-form UR solver (`URKinematics`, after Hawkins 2013). It inverts the
> same URDF joint chain that forward kinematics uses, so each of the up to eight arm shapes it returns reaches
> the target pose to floating-point precision. The notebook checks that residual for every branch.

## Demos

All demos run from the repo root after `pip install -e ".[all]"`, and each is numbered after its chapter. Demos
`00`, `03` and the `05` Meshcat one open a 3D view in your browser; the others print or plot.

| Demo | What you'll see |
|---|---|
| [**00_start_here**](demos/00_start_here.py) | **Start here.** The arm swings 90° around three obstacles: plan, smooth, time, play back |
| [03_ik_goal_meshcat](demos/03_ik_goal_meshcat.py) | Browser 3D, one Enter key-press per step: an IK goal, a plan around two obstacles, playback with an end-effector trail |
| [04_collision_checking](demos/04_collision_checking.py) | Boxes, spheres and cylinders placed near the path, plus a log of every collision the planner hit |
| [05_compare_planners](demos/05_compare_planners.py) | Planners benchmarked over 10 runs each, with median and spread (`--runs`, `--parameterizer ruckig`) |
| [05_planners_meshcat](demos/05_planners_meshcat.py) | Several planners' paths overlaid in one scene (`--planners`, `--execute` to animate) |
| [07_plan_and_time](demos/07_plan_and_time.py) | The whole pipeline in one short script: plan, time-parameterize, print the result |
| [07_trajectory_plots](demos/07_trajectory_plots.py) | Matplotlib tour: joint profiles, 3D end-effector path, phase portraits, stick-figure arm |
| [09_toppra_vs_ruckig](demos/09_toppra_vs_ruckig.py) | Position, velocity, acceleration and jerk plots, TOPP-RA versus Ruckig |
| [10_tracking_controller](demos/10_tracking_controller.py) | A 1 kHz joint controller tracking the plan: turn off feedforward, drop waypoints or add latency (`--no-feedforward`, `--waypoint-dt`, `--latency`) |

## Notebooks

Click a badge to run a notebook in Google Colab, or run them locally:

```bash
pip install -e ".[notebooks]" notebook
jupyter notebook notebooks/       # or run them all headless: python -m pytest --nbmake notebooks/
```

| Notebook | What you do | |
|---|---|---|
| [01_configuration_space](notebooks/01_configuration_space.ipynb) | Sweep a 2-link arm's C-space and watch a round obstacle become a curved forbidden region | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb) |
| [02_forward_kinematics](notebooks/02_forward_kinematics.ipynb) | Chain the UR5's URDF transforms by hand, then find where the Jacobian loses rank (singularities) | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/02_forward_kinematics.ipynb) |
| [03_ik_solutions](notebooks/03_ik_solutions.ipynb) | Ask IK for one pose, get several arm shapes back, and check how close each really gets | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/03_ik_solutions.ipynb) |
| [05_rrt_step_by_step](notebooks/05_rrt_step_by_step.ipynb) | Build RRT from scratch and watch the tree grow under different seeds | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/05_rrt_step_by_step.ipynb) |
| [08_timing_comparison](notebooks/08_timing_comparison.ipynb) | Time the same path with TOPP-RA and Ruckig and compare the profiles | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/08_timing_comparison.ipynb) |

## Exercises and challenges

Chapters 01 to 09 each come with a small file in [`exercises/`](exercises) where you write one real piece of a planner
(a link-collision test, the Jacobian, an IK branch filter, `nearest` and `steer` for RRT, a shortcut pass, a rest-to-rest
timing, and more). Checks give instant, friendly feedback:

```bash
python -m exercises check 05     # one chapter
python -m exercises check all    # everything
```

Then try to beat the repo's own reference entries in three challenges: **fewest collision checks**, **shortest path**
around demo 00's obstacles, and **fastest trajectory** within the limits:

```bash
python -m exercises challenge
```

See [exercises/README.md](exercises/README.md) for the rules.

## Where things live

| Folder | What's inside |
|---|---|
| [`docs/`](docs) | The explainers (the course text). Start here. |
| [`notebooks/`](notebooks) | Hands-on, plot-heavy companions to chapters 01, 02, 03, 05 and 08 |
| [`demos/`](demos) | Runnable end-to-end scripts (see the table above) |
| [`exercises/`](exercises) | Auto-checked exercises and challenges; reference solutions in `exercises/solutions/` |
| [`core/`](core) | Robot model and kinematics, C-space, collision checking, path smoothing |
| [`planners/`](planners) | From-scratch NumPy planners (RRT, RRT-Connect, RRT\*, PRM) and a table-driven OMPL wrapper |
| [`parameterization/`](parameterization) | TOPP-RA and Ruckig: path to trajectory |
| [`visualization/`](visualization) | Matplotlib plots and the Meshcat browser viewer |
| [`robots/ur5/`](robots/ur5) | The UR5 URDF everything is modelled on |
| [`tests/`](tests) | pytest suite (OMPL-dependent tests are marked `ompl`) |

## Run the tests

```bash
pip install -e ".[all,test]"
pytest tests/                  # everything
pytest tests/ -m "not ompl"    # skip the tests that need OMPL
```

## Contributing

Found a confusing explanation, a wrong claim, or a bug? Please [open an issue](https://github.com/autonomics-labs/arm-planning-is-not-magic/issues/new/choose).
Teaching fixes are as welcome as code. See [CONTRIBUTING.md](CONTRIBUTING.md) for setup, style, and how to add a
planner, a collision shape or a chapter. Look for [`good first issue`](https://github.com/autonomics-labs/arm-planning-is-not-magic/labels/good%20first%20issue).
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
