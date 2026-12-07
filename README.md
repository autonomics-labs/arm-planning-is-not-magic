<div align="center" markdown="1">

# arm-planning-is-not-magic 🦾

**Learn how a robot arm finds a collision-free motion, from joint angles to a timed trajectory,
by running, plotting and breaking every step yourself.**

[![CI](https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/autonomics-labs/arm-planning-is-not-magic)](https://github.com/autonomics-labs/arm-planning-is-not-magic/releases)
[![Python](https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12%20%7C%203.13-blue)](pyproject.toml)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)
[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb)

<a href="docs/assets/start_here_meshcat.png"><picture>
  <source srcset="docs/assets/start_here_meshcat.png" media="(prefers-reduced-motion: reduce)">
  <img src="docs/assets/hero.gif" width="800"
       alt="Animation captured from demos/00_start_here.py in the Meshcat browser viewer: the UR5, drawn with Universal Robots' own meshes in grey, blue and black, starts beside a red slab, lifts its forearm up and over the slab and an orange pillar, and lowers to the goal on the other side, following its planned path drawn as a thin orange line.">
</picture></a>

<sub>The start-here demo, captured from Meshcat: the UR5 plans, smooths and times a 90° swing around three obstacles.
Click it for a still image; with "reduce motion" switched on, you only see the still.
What you're looking at: Universal Robots' own UR5 meshes, for display only; planning uses the simple capsule model of
<a href="docs/04_collision_checking.md">chapter 04</a>.</sub>

</div>

---

Motion planners feel like magic: you give MoveIt (the standard ROS motion-planning framework) a goal, and the arm
somehow gets there without hitting anything. This repo opens the box. You build the stack **in the order it actually
works** (configuration space, forward and inverse kinematics, collision checking, sampling-based planning, path
smoothing, time parameterization, and finally the controller that executes it) on a simulated UR5, an industrial arm
with six joints (six degrees of freedom, "6-DOF"). Every chapter has a short explainer with real figures, a notebook or demo you can run, a
"Break it" experiment where you change one thing and predict what happens, and exercises that check themselves.

**Who it's for:** you've used (or want to use) MoveIt and OMPL (the Open Motion Planning Library, MoveIt's default
planners) and want to know *what they actually do*.
You need Python 3.10–3.13 and comfort with NumPy and vectors. No ROS, no robot, no GPU.
**It is not** a MoveIt replacement, a ROS tutorial, or a production planner.

## Quickstart (Linux & macOS 15+, about 1 minute)

```bash
git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git && cd arm-planning-is-not-magic
python3 --version                  # needs 3.10–3.13 (stock macOS python3 is 3.9: brew install python@3.12)
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[all]"            # core + OMPL planners + Meshcat viewer (on macOS/ARM, toppra builds from source: needs a C compiler)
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

<table>
<tr>
<td align="center" width="50%"><a href="demos/00_start_here.py"><img src="docs/assets/start_here_meshcat.png" width="400" alt="Meshcat view of the UR5, drawn with Universal Robots' own meshes, mid-motion with its arm raised over a red slab and its planned path drawn as an orange line"></a><br><b>3D in your browser:</b> demo 00 mid-motion (<a href="docs/06_path_smoothing.md">chapter 06</a>)</td>
<td align="center" width="50%"><a href="demos/05_planners_meshcat.py"><img src="docs/assets/planners_meshcat.png" width="400" alt="Meshcat view of the UR5, drawn with Universal Robots' own meshes, beside a blue sphere obstacle, with four colored end-effector paths from RRT-Connect, RRT*, KPIECE1 and BKPIECE1"></a><br><b>Four planners, one problem:</b> demo 05 overlays their paths (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
</tr>
<tr>
<td align="center" width="50%"><a href="docs/01_configuration_space.md"><img src="docs/figures/01_cspace_2link_twin.png" width="400" alt="Left: a 2-link arm and two disks in the workspace. Right: the same scene in configuration space, where the disks become curved forbidden bands"></a><br><b>A disk becomes a curved band</b> in C-space (<a href="docs/01_configuration_space.md">chapter 01</a>)</td>
<td align="center" width="50%"><a href="docs/05_sampling_based_planning.md"><img src="docs/figures/05_sampling_planners.png" width="400" alt="Four panels: RRT, RRT-Connect, RRT* and PRM search trees on the same 2-joint C-space, each with its path, length and collision-check count"></a><br><b>Watch the trees grow:</b> RRT, RRT-Connect, RRT*, PRM from scratch (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
</tr>
<tr>
<td align="center" width="50%"><a href="demos/05_compare_planners.py"><img src="docs/assets/compare_planners.png" width="400" alt="Terminal output: a table comparing from-scratch and OMPL planners by success rate, planning time, path length, waypoints and trajectory duration"></a><br><b>Benchmarks you can rerun:</b> <code>python demos/05_compare_planners.py</code> (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
<td align="center" width="50%"><a href="exercises/README.md"><img src="docs/assets/exercises_check.png" width="400" alt="Terminal output: an exercise check that first fails with the hint 'The step must be exactly step long' and then passes all six checks"></a><br><b>Exercises that answer back:</b> <code>python -m exercises check 05</code> (<a href="exercises/README.md">exercises</a>)</td>
</tr>
<tr>
<td align="center" width="50%"><a href="demos/10_tracking_controller.py"><img src="docs/assets/tracking_controller.png" width="400" alt="Two plots of joint tracking error over time: about 0.03 degrees with feedforward, up to 0.56 degrees without"></a><br><b>Break it and measure:</b> feedforward on vs off (<a href="docs/10_controllers_and_execution.md">chapter 10</a>)</td>
<td align="center" width="50%"><a href="docs/08_toppra.md"><img src="docs/figures/08_toppra_phase_profile.png" width="400" alt="Left: TOPP-RA's path speed along a path, timed as one smooth curve versus stopping at each waypoint. Right: the resulting joint velocities staying inside the plus and minus v_max lines"></a><br><b>Time-optimal timing, visualized:</b> TOPP-RA (<a href="docs/08_toppra.md">chapter 08</a>)</td>
</tr>
</table>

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

With those seeds, on macOS arm64 with OMPL 2.0.1, you should see:

```text
                waypoints    length  stop at each  one curve
raw RRT-Connect        40 11.23 rad       23.21 s     7.95 s
shortcut                3  5.05 rad        4.11 s     4.15 s
smooth_path           100  5.15 rad       24.41 s     4.11 s
```

On another OS or CPU the same seeds can give a different raw path (on Linux x86-64 we got 44 waypoints and 12.3 rad,
on Linux aarch64 45 and 12.3 rad), and with it every number. The pattern stays the same.

Read the right-hand columns first. The same geometry takes **23.2 s** if the arm stops at each of the raw path's 40
waypoints, but **8.0 s** if TOPP-RA times it as one smooth curve, which is the default. Waypoints are geometry, not
places to stop. Shortcutting then removes the detours, leaving 3 waypoints. `smooth_path` rounds the remaining corner
and re-checks the curve against obstacles and joint limits. Its 100 samples would mean 100 stops (24.4 s), but as one
curve they take 4.1 s: **about 2× faster than the raw path timed the same way** (8.0 s), and more than 5× faster than
stopping at each raw waypoint. Change the seeds and the numbers change, because sampling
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

Read the chapters in order. Files that belong to a chapter start with its number: `docs/NN_*.md`, and where the
chapter has one, `notebooks/NN_*.ipynb`, `demos/NN_*.py` and `exercises/chNN_*.py`. The whole path takes about 7½ hours. Times
include running the notebook or demo.

| # | Chapter | Time | Read | Run | See it |
|---|---|---|---|---|---|
| 00 | Setup | ~10 min | [00_setup](docs/00_setup.md) |  | [00_start_here](demos/00_start_here.py) |
| 01 | Configuration space | ~40 min | [01_configuration_space](docs/01_configuration_space.md) | [01_configuration_space.ipynb](notebooks/01_configuration_space.ipynb) |  |
| 02 | Forward kinematics & the Jacobian | ~45 min | [02_forward_kinematics](docs/02_forward_kinematics.md) | [02_forward_kinematics.ipynb](notebooks/02_forward_kinematics.ipynb) | [02_fk_jacobian](demos/02_fk_jacobian.py) |
| 03 | IK is not planning | ~35 min | [03_ik_vs_planning](docs/03_ik_vs_planning.md) | [03_ik_solutions.ipynb](notebooks/03_ik_solutions.ipynb) | [03_ik_goal_meshcat](demos/03_ik_goal_meshcat.py) |
| 04 | Collision checking | ~25 min | [04_collision_checking](docs/04_collision_checking.md) | [04_collision_checking.ipynb](notebooks/04_collision_checking.ipynb) | [04_collision_checking](demos/04_collision_checking.py) |
| 05 | Sampling-based planning | ~45 min | [05_sampling_based_planning](docs/05_sampling_based_planning.md) | [05_rrt_step_by_step.ipynb](notebooks/05_rrt_step_by_step.ipynb) | [05_compare_planners](demos/05_compare_planners.py), [05_planners_meshcat](demos/05_planners_meshcat.py) |
| 06 | Path smoothing | ~35 min | [06_path_smoothing](docs/06_path_smoothing.md) | [06_path_smoothing.ipynb](notebooks/06_path_smoothing.ipynb) | [00_start_here](demos/00_start_here.py) |
| 07 | Path vs trajectory | ~35 min | [07_path_vs_trajectory](docs/07_path_vs_trajectory.md) | [07_path_vs_trajectory.ipynb](notebooks/07_path_vs_trajectory.ipynb) | [07_plan_and_time](demos/07_plan_and_time.py), [07_trajectory_plots](demos/07_trajectory_plots.py) |
| 08 | TOPP-RA | ~50 min | [08_toppra](docs/08_toppra.md) | [08_timing_comparison.ipynb](notebooks/08_timing_comparison.ipynb) |  |
| 09 | Ruckig vs TOPP-RA | ~35 min | [09_ruckig_vs_toppra](docs/09_ruckig_vs_toppra.md) | [09_ruckig_vs_toppra.ipynb](notebooks/09_ruckig_vs_toppra.ipynb) | [09_toppra_vs_ruckig](demos/09_toppra_vs_ruckig.py) |
| 10 | Controllers & execution | ~25 min | [10_controllers_and_execution](docs/10_controllers_and_execution.md) | [10_controllers_and_execution.ipynb](notebooks/10_controllers_and_execution.ipynb) | [10_tracking_controller](demos/10_tracking_controller.py) |
| A1 | Appendix: Ceres & trajectory optimization | ~25 min | [A1_ceres_and_trajectory_optimization](docs/A1_ceres_and_trajectory_optimization.md) | | |
| A2 | Appendix: Seidel & linear programming | ~20 min | [A2_seidel_and_linear_programming](docs/A2_seidel_and_linear_programming.md) | | |
| A3 | Appendix: nearest neighbours | ~25 min | [A3_nearest_neighbours](docs/A3_nearest_neighbours.md) | | |

Stuck on a word? The [glossary](docs/glossary.md) defines every term in one sentence and links the chapter that teaches it.

Teaching a class? The [teaching guide](docs/teaching_guide.md) has 4- and 10-week syllabi, graded assignments and lab setup.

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
| [02_fk_jacobian](demos/02_fk_jacobian.py) | The wrist turns through a singularity: watch the manipulability index and the velocity ellipse collapse at `q5 = 0` |
| [03_ik_goal_meshcat](demos/03_ik_goal_meshcat.py) | Browser 3D, one Enter key-press per step: an IK goal, a plan around two obstacles, playback with an end-effector trail |
| [04_collision_checking](demos/04_collision_checking.py) | Boxes, spheres and cylinders placed near the path, plus a log of every collision the planner hit |
| [05_compare_planners](demos/05_compare_planners.py) | Planners benchmarked over repeated seeded runs, with median and spread (`--runs`, `--parameterizer ruckig`) |
| [05_planners_meshcat](demos/05_planners_meshcat.py) | Several planners' paths overlaid in one scene (`--planners`, `--execute` to animate) |
| [07_plan_and_time](demos/07_plan_and_time.py) | The whole pipeline in one short script: plan, time-parameterize, print the result |
| [07_trajectory_plots](demos/07_trajectory_plots.py) | Matplotlib tour: joint profiles, 3D end-effector path, phase portraits, stick-figure arm |
| [09_toppra_vs_ruckig](demos/09_toppra_vs_ruckig.py) | Position, velocity, acceleration and jerk plots, TOPP-RA versus Ruckig |
| [10_tracking_controller](demos/10_tracking_controller.py) | A 1 kHz joint controller tracking the plan: turn off feedforward, drop waypoints or add latency (`--no-feedforward`, `--waypoint-dt`, `--latency`) |

## Notebooks

Click a badge to run a notebook in Google Colab, or run them locally:

```bash
pip install -e ".[notebooks]"
jupyter notebook notebooks/       # or run them all headless: python -m pytest --nbmake notebooks/
```

| Notebook | What you do | |
|---|---|---|
| [01_configuration_space](notebooks/01_configuration_space.ipynb) | Sweep a 2-link arm's C-space and watch a round obstacle become a curved forbidden region | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb) |
| [02_forward_kinematics](notebooks/02_forward_kinematics.ipynb) | Chain the UR5's URDF transforms by hand, then find where the Jacobian loses rank (singularities) | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/02_forward_kinematics.ipynb) |
| [03_ik_solutions](notebooks/03_ik_solutions.ipynb) | Ask IK for one pose, get several arm shapes back, and check how close each really gets | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/03_ik_solutions.ipynb) |
| [04_collision_checking](notebooks/04_collision_checking.ipynb) | Build the UR5's capsule model, test it against boxes, spheres, the floor and itself, and see why exact distances beat sampling | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/04_collision_checking.ipynb) |
| [05_rrt_step_by_step](notebooks/05_rrt_step_by_step.ipynb) | Build RRT from scratch and watch the tree grow under different seeds | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/05_rrt_step_by_step.ipynb) |
| [06_path_smoothing](notebooks/06_path_smoothing.ipynb) | Shortcut a jagged RRT path, fit a curve, and watch the collision-checked fallback kick in | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/06_path_smoothing.ipynb) |
| [07_path_vs_trajectory](notebooks/07_path_vs_trajectory.ipynb) | Time the same geometry three ways and see where waypoints, speed and curvature really matter | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/07_path_vs_trajectory.ipynb) |
| [08_timing_comparison](notebooks/08_timing_comparison.ipynb) | Time the same path with TOPP-RA and Ruckig and compare the profiles | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/08_timing_comparison.ipynb) |
| [09_ruckig_vs_toppra](notebooks/09_ruckig_vs_toppra.ipynb) | Compare jerk-limited Ruckig with time-optimal TOPP-RA on one path, profile by profile | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/09_ruckig_vs_toppra.ipynb) |
| [10_controllers_and_execution](notebooks/10_controllers_and_execution.ipynb) | Track a planned trajectory with a simulated controller and break it with latency and sparse waypoints | [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/10_controllers_and_execution.ipynb) |

## Exercises and challenges

Chapters 01 to 10 each come with a small file in [`exercises/`](exercises) where you write one real piece of a planner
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
| [`notebooks/`](notebooks) | Hands-on, plot-heavy companions to chapters 01 to 10 |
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
- K. P. Hawkins, [Analytic inverse kinematics for the Universal Robots UR-5/UR-10 arms](https://hdl.handle.net/1853/50782), 2013 (the UR IK in chapter 03)
- H. Pham & Q.-C. Pham, [A new approach to time-optimal path parameterization based on reachability analysis](https://arxiv.org/abs/1707.07239), 2018 (TOPP-RA)
- L. Berscheid & T. Kröger, [Jerk-limited real-time trajectory generation with arbitrary target states](https://arxiv.org/abs/2105.04830), 2021 (Ruckig)
- Libraries used here: [OMPL](https://ompl.kavrakilab.org/), [toppra](https://github.com/hungpham2511/toppra), [Ruckig](https://github.com/pantor/ruckig), [Meshcat](https://github.com/meshcat-dev/meshcat-python). The production stack this demystifies: [MoveIt](https://moveit.ai/)

## Cite

If you use this material in teaching or research, please cite it. GitHub's **Cite this repository** button
(from [CITATION.cff](CITATION.cff)) gives APA and BibTeX.

## License

[MIT](LICENSE): use it, break it, teach with it.

The UR5 meshes in `robots/ur5/meshes/` are © Universal Robots (BSD-3-Clause), copied unmodified from their
official ROS 2 description; see [robots/ur5/meshes/NOTICE](robots/ur5/meshes/NOTICE).
