<div align="center" markdown="1">

# arm-planning-is-not-magic 🦾

**Learn how a robot arm finds a collision-free motion, from joint angles to a timed trajectory,
by running, plotting and breaking every step yourself.**

[![CI](https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/autonomics-labs/arm-planning-is-not-magic)](https://github.com/autonomics-labs/arm-planning-is-not-magic/releases)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25690391.svg)](https://doi.org/10.5281/zenodo.25690391) [![License: MIT](https://img.shields.io/badge/code-MIT-green)](LICENSE) [![Text and figures: MIT or CC BY 4.0](https://img.shields.io/badge/text_and_figures-MIT_or_CC_BY_4.0-green)](LICENSE-docs)

**[▶ Try it now in your browser, no install](https://autonomics-labs.github.io/arm-planning-is-not-magic/latest/01_configuration_space/)** · **[🎬 Watch the short video clips](https://autonomics-labs.github.io/arm-planning-videos/)**<br>
or run chapter 01's notebook: [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/01_configuration_space.ipynb)

</div>

## What will I learn?

How a six-joint arm (a simulated UR5) plans a motion that hits nothing:
configuration space → collision checking → sampling-based planners → path smoothing → time-optimal timing → execution.

## What's different?

- You build each step from scratch in readable Python, then compare it with OMPL, the library MoveIt plans with
  (and, optionally, with MoveIt 2 itself).
- A live widget in every chapter from 01 to 10, and exercises that check themselves.
- Free and open source, with the course as a PDF in every release since 1.3.0.

## Can I try it now?

Yes: the link above opens chapter 01, whose widget is ready in under a second. The notebooks run in Colab or, with no
account, in your browser (beta), and the full install takes about a minute ([three ways in](#three-ways-in)).

## Is it for me?

- **Yes, if** you use or want to use a planner like MoveIt and want to know what it does inside.
- **You need** Python and NumPy basics and vectors; chapter 02 adds matrix products, the transpose and the cross
  product, with refreshers. No ROS, robot or GPU.
- **Main path: chapters 00–10 and 12, about 7 hours**, then optional deeper material.
- **It is not** a MoveIt replacement, a ROS tutorial or a production planner.

<div align="center" markdown="1">

<a href="docs/assets/hero_still.png"><picture>
  <source srcset="docs/assets/hero_still.png" media="(prefers-reduced-motion: reduce)">
  <img src="docs/assets/hero.gif" width="800"
       alt="Animation captured in the viser browser viewer: the UR5, drawn with Universal Robots' own meshes, solves demo 00's problem four times, moving its tool from a teal start beside a red slab, over the slab and an orange pillar, to a yellow goal, with red, green and blue axes marking the tool and goal frames. Each planner's path has been shortened with shortcuts between points along it, so all four are short. RRT*, RRT-Connect and PRM play at five times speed, each with its tool path drawn as a thick colored line, while a scoreboard ranked by execution time fills in with planning time, execution time and joint-space path length, raw (as planned) then smoothed: RRT* planning 4.63 s, execution 3.12 s, raw 6.05 to 2.88 rad; RRT-Connect planning 9 ms, execution 3.07 s, raw 11.53 to 2.65 rad; PRM planning 123 ms, execution 2.53 s, raw 7.68 to 2.24 rad. Last comes RRT, the shortest and quickest-to-execute motion of the four on this seed (planning 328 ms, execution 2.33 s, raw 12.06 to 2.09 rad), ticked on the scoreboard and labelled shortest motion on seed 1; it plays at real speed along a green path, with the other three paths faint behind it.">
</picture></a>

<sub>Planning times are machine-specific (an Apple M3 Pro here).
RRT* finds a shorter raw path than RRT (median 7.53 vs 9.80 rad over 30 seeds; on seed 1, 6.05 vs 12.06) and solved all 30 seeds to RRT's 24, but pays in planning time.
<a href="docs/06_path_smoothing.md#when-no-two-waypoints-can-see-each-other">Chapter 06's point shortcuts</a> then even them out.
Which one ends shortest depends on which way round the slab its first path went.</sub>

</div>

<details>
<summary>What you're looking at</summary>

<sub>Demo 00's problem, captured from viser: four of the course's own planners (<a href="docs/05_sampling_based_planning.md">chapter 05</a>) on seed 1. Each path is shortened with 150 shortcuts between random points on it, not only between its waypoints
(checked every 0.01 rad; <a href="docs/06_path_smoothing.md#when-no-two-waypoints-can-see-each-other">chapter 06</a>),
smoothed with its corners rounded one by one where the curve through all of them would hit something, and timed with
TOPP-RA. Demo 00 itself shortcuts between waypoints only.
The planners run with their default settings: a 2.5 rad step, goal bias 0.2 (0.25 for RRT*), RRT* rewiring within 3.25 rad,
at most 8,000 iterations for RRT, 5,000 for RRT-Connect and 40,000 for RRT*, and 150 samples for PRM. RRT* stops 50
iterations after its first path, so it hardly refines it: on seed 1, rewiring shortened it by nothing. Its raw path
is 4 waypoints and 6.05 rad; smoothed as demo 00 does, it loops round behind the base (6.65 rad, 5.37 s of motion), and the point
shortcuts take it to 2.88 rad and 3.12 s of motion.
The scoreboard labels both <strong>planning time</strong> (wall-clock compute time of <code>ScratchPlanner.plan()</code> on an Apple M3 Pro Mac, which varies by machine) and <strong>execution time</strong> (TOPP-RA's execution duration along the smoothed path), alongside each path's length in joint space (radians, all joints together), raw (as the planner returned it) then smoothed; the line drawn is the tool's path,
which ranks the planners differently (<a href="docs/05_sampling_based_planning.md#reading-a-planner-comparison">chapter 05</a>).
The shortest path found for this problem is about 1.9 rad
(<a href="docs/05_sampling_based_planning.md#8-rrt-and-asymptotic-optimality">chapter 05, "How far from optimal?"</a>).
RRT has the shortest motion <em>on this seed</em>, so it plays last at real speed; the others play at 5×.
<strong>It is not the quickest to execute in general, nor the fastest to plan.</strong> Over seeds 1–30 on the same problem, RRT-Connect had the shortest motion on 11,
RRT on 9, RRT* on 5 and PRM on 5, with median execution times of 3.08, 2.84, 3.09 and 3.22 s — while median planning times on an Apple M3 Pro were 7 ms (RRT-Connect), 126 ms (PRM), 210 ms (RRT) and 636 ms (RRT*). RRT also found no path within its
budget on 6 of the seeds (<code>python tools/capture_readme_media.py --hero-seeds 30</code>). Different settings would
rank them differently again; <a href="docs/05_sampling_based_planning.md#reading-a-planner-comparison">chapter 05</a> says how to read a planner comparison.
Click it for a still image; with "reduce motion" switched on, you only see the still.
The arm is drawn with Universal Robots' own UR5 meshes, for display only; planning uses the simple capsule model of
<a href="docs/04_collision_checking.md">chapter 04</a>, sized to enclose these meshes. A planned path keeps the drawn arm
clear of every obstacle <em>at every configuration that was checked</em>: every 0.1 rad along the planner's edges and
every 0.01 rad along the shortcuts and the smoothed curve. Between two checks nothing is seen, which is how a thin enough obstacle can
slip through (<a href="docs/04_collision_checking.md#8-resolution-interpolation-and-lies">chapter 04, section 8</a>).</sub>

</details>

---

## Three ways in

Pick the one that fits your next ten minutes. They go deeper in this order, and you can switch any time.

1. **Read and play, nothing to install.** Open
   [chapter 01 on the course website](https://autonomics-labs.github.io/arm-planning-is-not-magic/latest/01_configuration_space/)
   and drag the arm in its configuration-space widget: a round obstacle becomes a curved band in joint space.
   Every chapter from 01 to 10 has a widget like it. *The widget is ready in under a second (about 2.5 s on a slow mobile
   connection).*
2. **Run the notebooks, nothing to install.**
   [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/01_configuration_space.ipynb)
   All ten run in Google Colab (you need a Google account). Their first cell installs the course, in about 4 s once
   Colab has started. Eight of them also run **in your browser (beta)**, with no account: Python runs inside the
   page. The first visit downloads about 55 MB (cached afterwards); after that a notebook is ready in about 12 s.
   Each chapter page has its badges.
3. **Install for the full course.** The Quickstart below: the demos with the 3D viewer, the OMPL planners and the
   exercises that check themselves. *About a minute from `git clone` to the first planned motion.*

Motion planners feel like magic: you give MoveIt (the standard ROS motion-planning framework) a goal, and the arm
somehow gets there without hitting anything. This repo opens the box. You build the stack **in the order it actually
works** (configuration space, forward and inverse kinematics, collision checking, sampling-based planning, path
smoothing, time parameterization, and finally the controller that executes it) on a simulated UR5, an industrial arm
with six joints (six degrees of freedom, "6-DOF"). Every chapter has a short explainer with real figures, a notebook or demo you can run, a
"Break it" experiment where you change one thing and predict what happens, and exercises that check themselves.

You need Python 3.10–3.13 for the install (the versions CI tests; on 3.14 it installs without the OMPL planners); the
notebooks and widgets need only a browser.

## Quickstart (Linux & macOS 15+, about 1 minute)

On macOS, run `xcode-select --install` once first if you haven't: pip compiles one dependency (toppra) there. On ARM
Linux, install a C compiler (`build-essential`).

```bash
git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git && cd arm-planning-is-not-magic
python3 --version                  # needs 3.10–3.13 (3.14: no OMPL) (stock macOS python3 is 3.9: brew install python@3.12)
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[all]"            # core + OMPL planners + 3D viewer (on macOS/ARM, toppra builds from source: needs a C compiler)
python demos/00_start_here.py
```

Open the `==> Open in browser: http://localhost:8080` link the demo prints. You'll watch the arm plan
and execute a 90° move around three obstacles.

On Windows (WSL2), macOS older than 15, or with Docker, follow [docs/00_setup.md](docs/00_setup.md).

## What you'll see

Every picture is a real capture of this repo running (regenerate them with `python tools/capture_readme_media.py`).

<table>
<tr>
<td align="center" width="50%"><a href="demos/00_start_here.py"><img src="docs/assets/start_here_viser.png" width="400" alt="Viser view of the UR5, drawn with Universal Robots' own meshes, mid-motion along a thick green tool path from a teal start to a yellow goal beyond a red slab and an orange pillar, with three other planners' short tool paths drawn faintly beside it"></a><br><b>3D in your browser:</b> demo 00's problem, mid-motion (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
<td align="center" width="50%"><a href="demos/05_planners_3d.py"><img src="docs/assets/planners_viser.png" width="400" alt="Viser view of the UR5, drawn with Universal Robots' own meshes, beside a blue sphere obstacle, with four colored end-effector paths from RRT-Connect, RRT*, KPIECE1 and BKPIECE1"></a><br><b>Four planners, one problem:</b> demo 05 overlays their paths (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
</tr>
<tr>
<td align="center" width="50%"><a href="docs/01_configuration_space.md"><img src="docs/assets/gallery/01_cspace_2link_twin.png" width="400" alt="Left: a 2-link arm and two disks in the workspace. Right: the same scene in configuration space, where the disks become curved forbidden bands"></a><br><b>A disk becomes a curved band</b> in C-space (<a href="docs/01_configuration_space.md">chapter 01</a>)</td>
<td align="center" width="50%"><a href="docs/05_sampling_based_planning.md"><img src="docs/assets/gallery/05_sampling_planners.png" width="400" alt="Four panels: RRT, RRT-Connect, RRT* and PRM search trees on the same 2-joint C-space, each with its path, length and collision-check count"></a><br><b>Watch the trees grow:</b> RRT, RRT-Connect, RRT*, PRM from scratch (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
</tr>
<tr>
<td align="center" width="50%"><a href="demos/05_compare_planners.py"><img src="docs/assets/compare_planners.png" width="400" alt="Terminal output: a table comparing from-scratch and OMPL planners by success rate, planning time, path length, waypoints and trajectory duration, then the settings each planner ran with"></a><br><b>Benchmarks you can rerun:</b> <code>python demos/05_compare_planners.py</code> (<a href="docs/05_sampling_based_planning.md">chapter 05</a>)</td>
<td align="center" width="50%"><a href="exercises/README.md"><img src="docs/assets/exercises_check.png" width="400" alt="Terminal output: an exercise check that first fails with the hint 'The step must be exactly step long' and then passes all six checks"></a><br><b>Exercises that answer back:</b> <code>python -m exercises check 05</code> (<a href="exercises/README.md">exercises</a>)</td>
</tr>
<tr>
<td align="center" width="50%"><a href="demos/10_tracking_controller.py"><img src="docs/assets/tracking_controller.png" width="400" alt="Two plots of joint tracking error over time: about 0.03 degrees with feedforward, up to 0.56 degrees without"></a><br><b>Break it and measure:</b> feedforward on vs off (<a href="docs/10_controllers_and_execution.md">chapter 10</a>)</td>
<td align="center" width="50%"><a href="docs/08_toppra.md"><img src="docs/assets/gallery/08_toppra_phase_profile.png" width="400" alt="Left: TOPP-RA's path speed along a path, timed as one smooth curve versus stopping at each waypoint. Right: the resulting joint velocities staying inside the plus and minus v_max lines"></a><br><b>Time-optimal timing, visualized:</b> TOPP-RA (<a href="docs/08_toppra.md">chapter 08</a>)</td>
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
short = shortcut_smoothing(raw, collision_check=in_collision, max_iterations=500,
                           rng=np.random.default_rng(1))  # random pairs: seeded, so the run repeats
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
raw RRT-Connect       227 11.23 rad       55.88 s     7.95 s
shortcut                3  3.39 rad        3.03 s     3.07 s
smooth_path           100  3.50 rad       20.40 s     3.03 s
```

On another OS or CPU the same seeds can give a different raw path, and with it every number. The pattern stays the
same.

Read the right-hand columns first. The same geometry takes **55.9 s** if the arm stops at each of the raw path's 227
waypoints, but **8.0 s** if TOPP-RA times it as one smooth curve, which is the default. Waypoints are geometry, not
places to stop. Shortcutting then removes the detours, leaving 3 waypoints. `smooth_path` rounds the remaining corner
and re-checks the curve against obstacles and joint limits. Its 100 samples would mean 100 stops (20.4 s), but as one
curve they take 3.0 s: **about 2.6× faster than the raw path timed the same way** (8.0 s), and more than 15× faster than
stopping at each raw waypoint. Change the seeds and the numbers change, because sampling
planners are random. *Why* the raw path looks like that, how to smooth it without hitting anything, and why the arm
needs time parameterization at all is what this repo teaches.

## What you'll learn

- [ ] Why planning happens in **configuration space**, and why a round obstacle turns into a strange shape there (ch. 01)
- [ ] How **forward kinematics** turns joint angles into a pose (homogeneous transforms, the URDF chain), and what the **Jacobian** and **singularities** are (ch. 02)
- [ ] Why **inverse kinematics** gives you *goals*, not *paths*, and why one pose has up to eight arm shapes (ch. 03)
- [ ] How **collision checking** works (capsules against boxes, spheres, cylinders, the floor and the arm itself) and why it is usually the largest cost (ch. 04)
- [ ] How **RRT, RRT-Connect, RRT\* and PRM** explore space, built from scratch in NumPy and compared with OMPL (ch. 05)
- [ ] Why raw planner paths are jagged, and how **shortcutting and collision-checked curves** fix them (ch. 06)
- [ ] The difference between a **path** and a **trajectory**, and how **TOPP-RA** and **Ruckig** add time (ch. 07–09)
- [ ] What happens after planning: **feedback, feedforward, latency, and why execution fails** (ch. 10)
- [ ] Where each of these lives in a **production stack** (MoveIt 2, ros2_control, an industrial controller), and what differs there (ch. 12)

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
chapter has one, `notebooks/NN_*.ipynb`, `demos/NN_*.py` and `exercises/chNN_*.py`. The whole path takes about 7 hours. Times
include running the notebook or demo. Click a chapter to read it. **Run** is the notebook (the badge opens it in Colab),
**See it** the demos, and **Write** the function you implement in `exercises/chNN_*.py`.

| # | Chapter | Time | Run | See it | Write |
|---|---|---|---|---|---|
| 00 | [Setup](docs/00_setup.md) | ~10 min | | [00_start_here](demos/00_start_here.py) | |
| 01 | [Configuration space](docs/01_configuration_space.md) | ~40 min | [notebook](notebooks/01_configuration_space.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/01_configuration_space.ipynb) | | [`arm_hits_circle`](exercises/ch01_configuration_space.py) |
| 02 | [Forward kinematics & the Jacobian](docs/02_forward_kinematics.md) | ~45 min | [notebook](notebooks/02_forward_kinematics.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/02_forward_kinematics.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/02_forward_kinematics.ipynb) | [02_fk_jacobian](demos/02_fk_jacobian.py) | [`geometric_jacobian`](exercises/ch02_forward_kinematics.py) |
| 03 | [IK is not planning](docs/03_ik_vs_planning.md) | ~35 min | [notebook](notebooks/03_ik_solutions.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/03_ik_solutions.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/03_ik_solutions.ipynb) | [03_ik_goal_3d](demos/03_ik_goal_3d.py) | [`select_ik_solution`](exercises/ch03_ik_vs_planning.py) |
| 04 | [Collision checking](docs/04_collision_checking.md) | ~25 min | [notebook](notebooks/04_collision_checking.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/04_collision_checking.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/04_collision_checking.ipynb) | [04_collision_checking](demos/04_collision_checking.py) | [`capsule_sphere_clearance`](exercises/ch04_collision_checking.py) |
| 05 | [Sampling-based planning](docs/05_sampling_based_planning.md) | ~45 min | [notebook](notebooks/05_rrt_step_by_step.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/05_rrt_step_by_step.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/05_rrt_step_by_step.ipynb) | [05_compare_planners](demos/05_compare_planners.py), [05_planners_3d](demos/05_planners_3d.py) | [`nearest`](exercises/ch05_sampling_based_planning.py), [`steer`](exercises/ch05_sampling_based_planning.py) |
| 06 | [Path smoothing](docs/06_path_smoothing.md) | ~35 min | [notebook](notebooks/06_path_smoothing.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/06_path_smoothing.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/06_path_smoothing.ipynb) | [00_start_here](demos/00_start_here.py) | [`shortcut`](exercises/ch06_path_smoothing.py) |
| 07 | [Path vs trajectory](docs/07_path_vs_trajectory.md) | ~35 min | [notebook](notebooks/07_path_vs_trajectory.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/07_path_vs_trajectory.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/07_path_vs_trajectory.ipynb) | [07_plan_and_time](demos/07_plan_and_time.py), [07_trajectory_plots](demos/07_trajectory_plots.py) | [`rest_to_rest_duration`](exercises/ch07_path_vs_trajectory.py) |
| 08 | [TOPP-RA](docs/08_toppra.md) | ~50 min | [notebook](notebooks/08_timing_comparison.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/08_timing_comparison.ipynb) | | [`slowest_speed_on_circle`](exercises/ch08_toppra.py) |
| 09 | [Ruckig vs TOPP-RA](docs/09_ruckig_vs_toppra.md) | ~35 min | [notebook](notebooks/09_ruckig_vs_toppra.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/09_ruckig_vs_toppra.ipynb) | [09_toppra_vs_ruckig](demos/09_toppra_vs_ruckig.py) | [`jerk_limited_ramp_time`](exercises/ch09_ruckig_vs_toppra.py) |
| 10 | [Controllers & execution](docs/10_controllers_and_execution.md) | ~25 min | [notebook](notebooks/10_controllers_and_execution.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/10_controllers_and_execution.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/10_controllers_and_execution.ipynb) | [10_tracking_controller](demos/10_tracking_controller.py) | [`control_torque`](exercises/ch10_controllers_and_execution.py), [`delay_error`](exercises/ch10_controllers_and_execution.py) |
| 12 | [From this course to a production robot](docs/12_production_robot.md) | ~30 min | | | |

### Optional: go further

None of these is needed for the path above, and none is counted in its 7 hours. Chapter 11 sits between 10 and 12
by number only: read it any time. Take them in any order, when a
topic comes up in your own work.

| # | Topic | Time | Run | See it | Write |
|---|---|---|---|---|---|
| 11 | [Constrained & Cartesian motion](docs/11_constrained_motion.md) | ~60 min | [notebook](notebooks/11_constrained_motion.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/11_constrained_motion.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/11_constrained_motion.ipynb) | [11_constrained_motion](demos/11_constrained_motion.py) | [`shortcut_on_manifold`](exercises/ch11_constrained_motion.py) |
| Capstone | [Pick and place, every chapter at once](docs/capstone.md) | ~2–3 h | | | [`pick_and_place`](exercises/my_capstone.py) |
| A1 | [Appendix: trajectory optimization (CHOMP) & Ceres](docs/A1_ceres_and_trajectory_optimization.md) | ~50 min | | [A1_chomp_ur5](demos/A1_chomp_ur5.py) | [`obstacle_cost`](exercises/a1_trajectory_optimization.py) |
| A2 | [Appendix: Seidel & linear programming](docs/A2_seidel_and_linear_programming.md) | ~20 min | | | |
| A3 | [Appendix: nearest neighbours](docs/A3_nearest_neighbours.md) | ~25 min | | | |
| A5 | [Bring your own arm: SO-101](docs/A5_bring_your_own_arm.md) | ~40 min | [Notebook](notebooks/A5_bring_your_own_arm.ipynb) | — | `check A5` |

### Advanced: after chapter 12

For readers who have finished the path above and want the next step. Each chapter is a demo, an exercise and a figure
(chapters 13, 14 and 15 also have a notebook; none has a widget), and none is counted in the 7 hours.

| # | Topic | Time | See it | Write |
|---|---|---|---|---|
| 13 | [Informed RRT\*: sample only where a shorter path can be](docs/13_informed_rrt_star.md) | ~60 min | [13_informed_rrt_star](demos/13_informed_rrt_star.py), [notebook](notebooks/13_informed_rrt_star.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/13_informed_rrt_star.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/13_informed_rrt_star.ipynb) | [`informed_sample`](exercises/ch13_informed_rrt_star.py) |
| 14 | [Optimization-based planning beyond CHOMP: STOMP and TrajOpt-lite](docs/14_optimization_planning.md) | ~50 min | [14_optimization_planning](demos/14_optimization_planning.py), [notebook](notebooks/14_optimization_planning.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/14_optimization_planning.ipynb) | [`stomp_update`](exercises/ch14_optimization_planning.py) |
| 15 | [Why production planners are so much faster](docs/15_production_speed.md) | ~50 min | [15_production_speed](demos/15_production_speed.py), [notebook](notebooks/15_production_speed.ipynb) [![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/15_production_speed.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/15_production_speed.ipynb) | [`capsules_hit_sphere_batch`, `edge_free_chunked`](exercises/ch15_production_speed.py) |

Stuck on a word? The [glossary](docs/glossary.md) defines every term in one sentence and links the chapter that teaches it.

Teaching a class? The [instructor kit](instructor/README.md) (grader, class repos, slides, lab handouts) and the reference solutions are in this repository. The teaching guide, with 4- and 10-week syllabi, graded assignments and lab setup, is for instructors on request: see [For instructors](docs/teaching_guide.md).
Pin your class to the newest `v2.2.x` release: only fixes ship there, for the whole term ([the support window](MAINTAINING.md#the-support-window)).

Prefer watching first? The [course video clips](https://autonomics-labs.github.io/arm-planning-videos/) are short narrated clips, with captions and transcripts, one for nearly every chapter and the capstone (CC BY 4.0). Each chapter's "At a glance" links its clip.

> [!NOTE]
> The IK chapter uses an exact, closed-form UR solver (`URKinematics`, after Hawkins 2013). It inverts the
> same URDF joint chain that forward kinematics uses, so each of the up to eight arm shapes it returns reaches
> the target pose to floating-point precision. The notebook checks that residual for every branch.

## Demos

The **See it** column above lists them. Run them from the repo root after `pip install -e ".[all]"`; add `--help`
for a demo's flags, or `--headless` for no windows. Demos `00`, `03` and `05_planners_3d` open a 3D view in your
browser; the others print or plot.

## Notebooks

Click a badge in the course map to run a notebook in Colab. To run them locally: `pip install -e ".[notebooks]"`,
then `jupyter notebook notebooks/`.

## Videos

Short narrated screen recordings (CC BY 4.0; a synthetic voice, with captions and transcripts) live on the
[course videos site](https://autonomics-labs.github.io/arm-planning-videos/), one for nearly every chapter and the capstone, with no
cookies, analytics or embeds.

## Exercises and challenges

Check the function from the **Write** column with `python -m exercises check NN`, then try to beat par in three
challenges with `python -m exercises challenge`. The rules are in [exercises/README.md](exercises/README.md).

## Where things live

| Folder | What's inside |
|---|---|
| [`docs/`](docs) | The explainers (the course text). Start here. |
| [`notebooks/`](notebooks) | Hands-on, plot-heavy companions to chapters 01 to 11, 13, 14 and 15 |
| [`demos/`](demos) | Runnable end-to-end scripts (see the [course map](#course-map)) |
| [`exercises/`](exercises) | Auto-checked exercises and challenges; reference solutions in `exercises/solutions/` |
| [`core/`](core) | Robot model and kinematics, C-space, collision checking, path smoothing |
| [`planners/`](planners) | From-scratch NumPy planners (RRT, RRT-Connect, RRT\*, PRM) and a table-driven OMPL wrapper |
| [`parameterization/`](parameterization) | TOPP-RA and Ruckig: path to trajectory |
| [`visualization/`](visualization) | Matplotlib plots and the 3D browser viewer (viser) |
| [`robots/ur5/`](robots/ur5) | The UR5 URDF everything is modelled on |
| [`tests/`](tests) | pytest suite (OMPL-dependent tests are marked `ompl`) |

## Contributing

Found a confusing explanation, a wrong claim, or a bug? Please [open an issue](https://github.com/autonomics-labs/arm-planning-is-not-magic/issues/new/choose).
Teaching fixes are as welcome as code. See [CONTRIBUTING.md](CONTRIBUTING.md) for setup, running the tests, style,
and how to add a planner, a collision shape or a chapter, and check the
[Wiki](https://github.com/autonomics-labs/arm-planning-is-not-magic/wiki) for FAQ, troubleshooting and roadmap pages.
Look for [`good first issue`](https://github.com/autonomics-labs/arm-planning-is-not-magic/labels/good%20first%20issue).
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
- Libraries used here: [OMPL](https://ompl.kavrakilab.org/), [toppra](https://github.com/hungpham2511/toppra), [Ruckig](https://github.com/pantor/ruckig), [viser](https://github.com/viser-project/viser). The production stack this demystifies: [MoveIt](https://moveit.ai/)

## Cite

If you use this material in teaching or research, please cite it. GitHub's **Cite this repository** button
(from [CITATION.cff](CITATION.cff)) gives APA and BibTeX. Each release is archived on Zenodo; the DOI
[10.5281/zenodo.25690391](https://doi.org/10.5281/zenodo.25690391) always points to the latest one.

## License

[MIT](LICENSE): use it, break it, teach with it.

The course text and figures (`docs/`, the notebooks' prose, `docs/figures/`, `instructor/`) are also offered under
[CC BY 4.0](LICENSE-docs) ([legal text](https://creativecommons.org/licenses/by/4.0/legalcode)): use them under MIT
**or** CC BY 4.0, whichever suits you. The code is MIT only. Third-party material keeps its own license (below).

**Third-party** (each keeps its own license):
the UR5, UR3e and UR10e meshes in `robots/` are © Universal Robots (BSD-3-Clause), unmodified from their official ROS 2
description ([notice](robots/ur5/meshes/NOTICE));
the SO-101 model in `robots/so101/` is from TheRobotStudio's SO-ARM100 project (Apache-2.0), with fitted collision capsules
and decimated meshes ([notice](robots/so101/NOTICE));
the vendored KaTeX in `docs/assets/katex/` is MIT; the widgets bundle built from `web/` includes three.js (MIT) and
urdf-loader (Apache-2.0). The [course video clips](https://autonomics-labs.github.io/arm-planning-videos/) live in their
own repository (CC BY 4.0).
