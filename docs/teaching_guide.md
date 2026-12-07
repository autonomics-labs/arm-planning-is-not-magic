# Teaching with Arm Planning Is Not Magic

> A guide for instructors: how to run this course as a 4-week module or a 10-week class, what to grade, how to set
> up the lab, and where students get stuck.

This course teaches how a robot arm finds and executes a collision-free motion. It follows the order a real motion
stack runs, on a simulated 6-joint UR5. Students read a short chapter, run a notebook or demo, break something on
purpose, then write a small piece of the planner themselves and get instant feedback.

Everything is free and MIT licensed. You may reuse, adapt and redistribute the chapters, figures, notebooks and
exercises in your own course; please keep the attribution (see [How to cite](#how-to-cite)).

## At a glance

- **Audience:** upper-level undergraduates or first-year graduate students in robotics, mechanical or computer
  engineering, and self-taught engineers moving into robotics.
- **Prerequisites:**
    - Python, including NumPy arrays;
    - vectors and matrices (dot product, matrix-vector product);
    - what a derivative is.

    No ROS, no robot hardware and no C++ are needed.

- **Self-study time:** about 6.5 hours for chapters 00–10 (the sum of each chapter's "At a glance"), plus about
  1 hour of optional appendices. In a class, plan on two to three times that once exercises, challenges and
  discussion are included.
- **Everything is checkable:**
    - every chapter from 01 to 10 has an auto-checked exercise (`python -m exercises check NN`);
    - three scored challenges compare a student's entry to the repo's reference ("par");
    - every "Break it" box quotes measured numbers that students can reproduce.

## The course map

Times are the chapters' own "At a glance" estimates for one student working alone.

| Ch | Topic | Reading | Hands-on | Notebook | Demo | Exercise (`python -m exercises check NN`) |
|---|---|---|---|---|---|---|
| 00 | [Setup](00_setup.md) | 10 min | — | — | `00_start_here.py` | — |
| 01 | [Configuration space](01_configuration_space.md) | 20 min | 20 min | 01 | — (notebook) | `arm_hits_circle` |
| 02 | [Forward kinematics](02_forward_kinematics.md) | 25 min | 20 min | 02 | `02_fk_jacobian.py` | `geometric_jacobian` |
| 03 | [IK is not planning](03_ik_vs_planning.md) | 20 min | 15 min | 03 | `03_ik_goal_meshcat.py` | `select_ik_solution` |
| 04 | [Collision checking](04_collision_checking.md) | 25 min | (notebook) | 04 | `04_collision_checking.py` | `capsule_sphere_clearance` |
| 05 | [Sampling-based planning](05_sampling_based_planning.md) | 25 min | 20 min | 05 | `05_compare_planners.py`, `05_planners_meshcat.py` | `nearest`, `steer` |
| 06 | [Path smoothing](06_path_smoothing.md) | 20 min | 15 min | 06 | `07_plan_and_time.py --shortcut-iterations` | `shortcut` |
| 07 | [Path vs trajectory](07_path_vs_trajectory.md) | 20 min | 15 min | 07 | `07_plan_and_time.py`, `07_trajectory_plots.py` | `rest_to_rest_duration` |
| 08 | [TOPP-RA](08_toppra.md) | 30 min | 20 min | 08 | `09_toppra_vs_ruckig.py` | `slowest_speed_on_circle` |
| 09 | [Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md) | 20 min | 15 min | 09 | `09_toppra_vs_ruckig.py` | `jerk_limited_ramp_time` |
| 10 | [Controllers and execution](10_controllers_and_execution.md) | 15 min | 10 min | 10 | `10_tracking_controller.py` | `control_torque`, `delay_error` |
| A1 | [Ceres and trajectory optimization](A1_ceres_and_trajectory_optimization.md) | 15 min | 10 min | — | (in the chapter) | — |
| A2 | [Seidel and linear programming](A2_seidel_and_linear_programming.md) | 10 min | 10 min | — | (in the chapter) | — |
| A3 | [Nearest neighbours](A3_nearest_neighbours.md) | 15 min | 10 min | — | (in the chapter) | — |

- **Notebooks:** they live in [`notebooks/`](../notebooks) and each has an "Open in Colab" badge.
- **Demos:** they live in [`demos/`](../demos). Every demo accepts `--headless` (print only) except where noted in its chapter.
- **Exercises:** they live in [`exercises/`](../exercises/README.md).
- **Glossary:** the [glossary](glossary.md) defines every acronym the chapters use (DOF, URDF, DH, OPW, AABB, …).

**Challenges** (`python -m exercises challenge`, rules in [`exercises/challenges.py`](../exercises/challenges.py)):

| Challenge | Score (lower wins) | Unlocks after |
|---|---|---|
| `fewest-checks` | collision checks used to plan around demo 00's three obstacles | chapter 05 |
| `shortest-path` | joint-space length of that path | chapters 05–06 |
| `fastest-trajectory` | duration of a fixed 12-waypoint path, within the velocity and acceleration limits | chapters 07–08 |

The planning entries are checked strictly: every edge a student returns is re-verified every 0.02 rad, so a path
that clips an obstacle is disqualified. A trajectory that breaks the limits or strays more than 0.01 rad from the
path is disqualified too.

---

## A 4-week module

For an intensive unit inside a larger robotics course: about 3 hours of class plus 4–6 hours of homework per week.

| Week | Read | Run in class | Homework (auto-checked) | Challenge |
|---|---|---|---|---|
| 1. Spaces and kinematics | 00, 01, 02, 03 | Lab setup (below); notebooks 01–02; demo 03 | Exercises 01, 02, 03 | — |
| 2. Collision and planning | 04, 05 (A3 optional) | Notebooks 04–05; demo 05; the "Break it" boxes in 04 and 05 | Exercises 04, 05 | Open `fewest-checks` and `shortest-path` |
| 3. From path to trajectory | 06, 07, 08, 09 | Demo 07 (`--mode`, `--shortcut-iterations`); notebooks 08–09 | Exercises 06, 07, 08, 09 | Open `fastest-trajectory`; planning challenges due |
| 4. Execution, wrap-up | 10 (A1, A2 optional) | Demo 10 with `--no-feedforward`, `--waypoint-dt`, `--latency` | Exercise 10; final project or quiz | Timing challenge due |

**What to skip if time is short:**

- the appendices;
- chapter 09 (keep the one-paragraph takeaway: jerk limits cost time);
- the Meshcat demos (the notebooks cover the same ideas without a browser).

## A 10-week class

For a full elective: one lecture and one lab per week. Lectures follow the chapter; labs run the notebook, the demo
and the "Break it" box, and start the exercise.

| Week | Lecture | Lab | Due this week |
|---|---|---|---|
| 1 | 00 Setup, 01 Configuration space | Install and verify (below); notebook 01; chapter 01 "Break it" | — |
| 2 | 02 Forward kinematics | Notebook 02; demo 02; Jacobian and singularities | Exercise 01 |
| 3 | 03 IK is not planning | Notebook 03; demo 03 (Meshcat) | Exercise 02 |
| 4 | 04 Collision checking | Notebook 04; demo 04; edge resolution and tunnelling | Exercise 03 |
| 5 | 05 Sampling-based planning (A3 as reading) | Notebook 05; demo 05; seeds, step size, goal bias | Exercise 04 |
| 6 | 06 Path smoothing | Notebook 06; demo 07 with `--shortcut-iterations 0` vs default | Exercise 05; open the planning challenges |
| 7 | 07 Path vs trajectory | Notebook 07; demo 07 `--mode stop_at_waypoints` vs smooth | Exercise 06 |
| 8 | 08 TOPP-RA (A2 as reading) | Notebook 08; the `GRID_STEP` "Break it" | Exercise 07; planning challenges due; open `fastest-trajectory` |
| 9 | 09 Ruckig vs TOPP-RA | Notebook 09; demo 09 with `--j-max` | Exercises 08, 09 |
| 10 | 10 Controllers and execution (A1 as reading) | Notebook 10; demo 10's flags; project presentations | Exercise 10; timing challenge and final project due |

---

## Suggested graded assignments

**Be aware before you grade:** the reference solutions are public in
[`exercises/solutions/`](../exercises/solutions) (and `python -m exercises check NN --solutions` runs them). That
is deliberate for self-learners, but it means a passing exercise proves completion, not understanding. Weight the
auto-checked part lightly and grade understanding through predictions, explanations and the challenges.

### 1. Exercises (auto-graded completion, ~20 %)

Students edit `exercises/chNN_*.py` and run `python -m exercises check NN`. The command exits with **0 when every
check passes** and 1 otherwise. Untouched stubs are reported as *waiting*, not as errors.

To grade a batch, copy each student's `exercises/chNN_*.py` into a clean clone and run:

```bash
python -m exercises check NN        # exit code 0 = every check passed; anything else is not a pass
```

Use that exit code as the grade. An untouched stub (reported as *waiting*) and a failing check both exit 1.

If you need a machine-readable report, pytest can write JUnit XML. Be careful: pytest counts untouched stubs as
**skipped**, not failed, so it exits 0 for a blank submission. Only count a report as a pass if it shows
`failures="0"` **and** `skipped="0"`:

```bash
python -m pytest exercises/checks/test_chNN.py -q -rs --junitxml=report-NN.xml
```

### 2. "Break it" prediction journal (~25 %)

Every chapter has a "Break it" box: change one thing, **predict**, then run. Students hand in a one-page journal
per chapter with three columns:

- the prediction, written *before* running;
- the measured result;
- a two-sentence explanation of the gap.

Grade the reasoning, not whether the prediction was right. This is the assignment that the public solutions cannot
shortcut.

### 3. Challenges (~20 %)

Students edit `exercises/my_challenges.py` and run `python -m exercises challenge`. It prints their score next to
par, and par is recomputed on the same machine, so scores are comparable within one lab setup.

Suggested bands:

- a valid entry: pass;
- beating par on one planning metric, or on the timing challenge: full marks;
- beating par on both `fewest-checks` and `shortest-path` at once: bonus. The two pull against each other, which is
  the point.

Ask for a short write-up of *what* they changed and *why it helps*. A class leaderboard (same machine, same
commit) works well for motivation.

### 4. Final project (~35 %), pick one

- **Contribute to the course.** Solve one of the open
  [good first issues](https://github.com/autonomics-labs/arm-planning-is-not-magic/issues?q=is%3Aissue+is%3Aopen+label%3A%22good+first+issue%22)
  (a capsule obstacle, new OMPL planners, a new challenge, a figure, tests) and open a pull request. CI and code
  review are part of the grade.
- **A new planner variant.** For example, lazy collision checking or bidirectional RRT* in
  [`planners/scratch.py`](../planners/scratch.py), with a seeded test. Compare it to the existing planners with
  `demos/05_compare_planners.py`.
- **A harder scene.** Build a narrow-passage obstacle set for the UR5 and benchmark the planners and smoothing on
  it. Report the success rate, collision checks, path length and trajectory duration over seeds.
- **Execution study.** With `demos/10_tracking_controller.py`, map tracking error against feedback bandwidth,
  waypoint spacing and latency. Then propose and test one mitigation, such as sending the reference early to
  compensate for a known latency.

---

## Lab setup

Pick one route per lab and test it on a lab machine before week 1.

| Route | Best for | Command |
|---|---|---|
| **pip** (recommended) | Linux, macOS 15+, Python 3.10–3.13 | `pip install -e ".[all,notebooks]"` |
| **Docker** | Windows without WSL2, locked-down lab images | `cd docker && docker compose build && docker compose up -d && docker compose exec arm-planning bash` |
| **Colab** | No install at all, Chromebooks, a first session | the "Open in Colab" badge on each notebook |

**pip (full steps in [chapter 00](00_setup.md)):**

```bash
git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git
cd arm-planning-is-not-magic
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[all,notebooks]"
```

- `.[all]` installs OMPL (from a prebuilt wheel, nothing compiles), Meshcat and pytest. `.[notebooks]` adds
  Jupyter.
- On **Windows**, use WSL2 with Ubuntu and follow the Linux steps, or use Docker. OMPL has no native Windows
  wheels.
- **Python 3.14** is not supported yet, because OMPL has no wheels for it.

**Docker:** see [`docker/README.md`](../docker/README.md). The [Makefile](../docker/Makefile) wraps it as `make build`,
`make up`, `make shell`.

**Colab:** each notebook's first cell installs the package from GitHub when it detects Colab (about a minute).
The notebooks run fully there. The Meshcat demos (00, 03, 05_planners_meshcat) open a browser 3D viewer and are
meant for a local install; their `--headless` mode prints results without it.

**The docs site** (https://autonomics-labs.github.io/arm-planning-is-not-magic/) renders every chapter and notebook,
and embeds interactive widgets in several chapters, with no install. It makes a good projector companion in lectures.

**Verify each machine (2 minutes):**

```bash
python demos/00_start_here.py --headless     # plans, smooths and times a UR5 motion; exits 0
python -m exercises list                     # lists chapters 01-10
python -m exercises check 05 --solutions     # "All 6 checks pass"
```

---

## Common student pitfalls

These come from a walkthrough of the course by a new learner on a fresh machine, and from the "Break it" boxes.

**Setup**

- **"`jupyter: command not found`" or "`No module named pytest`".** The student installed only part of the
  extras. Use `pip install -e ".[all,notebooks]"`. An older clone needs this re-run after `git pull`.
- **"The first demo hangs."** The first Matplotlib import on a fresh machine builds a font cache for 20–30 s, once.
  Warn students in week 1.
- **Numbers differ from the chapter.** Most demos are seeded and reproduce the quoted numbers exactly. Watch for
  two exceptions:
    - **OMPL:** results can differ across platforms and OMPL versions even with a seed, and OMPL honours its seed
      only once per Python process. For graded numbers, use the from-scratch planners (`ScratchPlanner`, which are
      bit-for-bit reproducible) or compare against par on the same machine.
    - **`--headless`:** some demos shrink their budgets in headless mode (`05_compare_planners.py` runs fewer, shorter
      trials), so only compare numbers produced with the same flags.
- **"My exercise says *waiting*."** That means the stub is untouched (it still raises `NotImplementedError`), not
  that it failed.

**Concepts**

- **IK ≠ planning.** A valid IK solution is a goal, not a path. Students often expect the arm to "just go there"
  (chapter 03).
- **Checking only the end effector.** Testing the hand instead of every link under-counts collisions badly. In
  chapter 01's "Break it", the tip-only test finds 43 forbidden configurations out of 2,500, while the either-link
  test finds 144.
- **"Why 8 capsules for a 6-joint arm?"** The collision model walks 9 skeleton points along the arm, which makes 8
  segments (chapter 04).
- **Checking edges too coarsely.** A coarse edge resolution lets a path tunnel through a thin obstacle while every
  checked sample looks free (chapter 04 and the "Break it" boxes in chapter 05).
- **"More goal bias is better."** At goal bias 1.0, RRT becomes greedy and gets stuck at the first wall
  (chapter 05).
- **Path parameter vs time.** `s ∈ [0, 1]` says *where* along the path; `t` says *when*. Students conflate them
  until chapter 07. Name the difference out loud whenever a path is written as `q(s)`.
- **"TOPP-RA respects the limits exactly."** It does at its gridpoints. Between them, on sharp corners, the
  acceleration can overshoot by about 6 %, and much more on a coarse grid (chapter 08's `GRID_STEP` "Break it").
- **"Feedback fixes everything."** Without feedforward, the tracking error is about 16 times larger (0.03° → 0.56°). Latency hurts
  more than either, because the arm trails the plan by speed × delay (chapter 10).
- **Jargon.** DOF, URDF, DH, OPW, AABB and "Voronoi bias" appear early. Point students to the
  [glossary](glossary.md).

---

## How to cite

The repository includes a [`CITATION.cff`](../CITATION.cff) file, so GitHub shows a **"Cite this repository"** button
in the sidebar that produces APA and BibTeX. Please cite the release you used:

```bibtex
@software{khan_arm_planning_is_not_magic,
  author  = {Khan, Shahwaz},
  title   = {Arm Planning Is Not Magic},
  url     = {https://github.com/autonomics-labs/arm-planning-is-not-magic},
  version = {<the release tag you used, e.g. v1.0.0>},
  year    = {2026},
  license = {MIT}
}
```

On slides or handouts adapted from the course, a line such as *"Adapted from Arm Planning Is Not Magic (S. Khan,
MIT License), github.com/autonomics-labs/arm-planning-is-not-magic"* is enough.

## Tell us how it went

- **Questions about a chapter:** GitHub Discussions, in the **Lessons** category.
- **A bug or a wrong number:** an issue.
- **You taught with it:** post in **Show and tell**. Your syllabus or assignment variants help the next instructor.

---

**Back to:** [the course](../README.md) · [Setup](00_setup.md) · [Exercises](../exercises/README.md)
