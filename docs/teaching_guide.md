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

- **Self-study time:** about 7 hours for chapters 00–10 and 12 (the sum of each chapter's "At a glance"), plus the
  optional material: chapter 11 (about 1 hour), the capstone (2–3 hours) and appendices A1–A3 (about 1½ hours). Chapters 04, 06, 07 and 10 also have notebooks that their "At a glance" times leave
  out: add about 15–20 minutes for each. In a class, plan on two to three times the total once exercises, challenges
  and discussion are included.
- **Everything is checkable:**
    - every chapter from 01 to 10 has an auto-checked exercise (`python -m exercises check NN`);
    - three scored challenges compare a student's entry to the repo's reference ("par");
    - every "Break it" box quotes measured numbers that students can reproduce.

## Adopt in an afternoon: the instructor kit

The [instructor kit](../instructor/README.md) has the tooling for running a class. It needs no GitHub Classroom, which
closed in August 2026.

- **A gradebook:** one private repo per student, created with two commands. Students get feedback on every push. At
  the deadline, `instructor/classroom.sh collect` grades each repo as of its last push (by GitHub's clock), in a
  clean copy of the course and a Docker sandbox with no network (student code is untrusted code), and writes
  `grades.csv`.
- **Slides:** a Marp deck drafted from any chapter (`tools/teaching_materials.py deck`), with the section text and
  the answers in the speaker notes, and the chapter's live widgets in the HTML version.
- **Lab handouts:** a printable two-page A4 sheet per chapter. Students write each prediction before running the
  experiment, then answer the quiz questions on the back. The answers aren't printed. Every release has them as
  PDFs, no install needed: [the latest release](https://github.com/autonomics-labs/arm-planning-is-not-magic/releases/latest) → `-handouts.zip`.
- **The answers story:** what to grade when the solutions are public (below, and in the kit).
- **A release to pin for the term:** the newest `v1.5.x`. Only fixes ship as `v1.5.x`, and none changes a check, an
  exercise's answer or a challenge's par; new material waits for 1.6.0, and 1.5.x keeps getting fixes for six months
  after it ([the support window](../MAINTAINING.md#the-support-window)).

## The course map

The chapters, their times, notebooks and demos are listed once, in the
[course map in the README](../README.md#course-map). Each chapter's "At a glance" splits its time into reading and
hands-on work. The exercises are listed in [`exercises/README.md`](../exercises/README.md), and the
[glossary](glossary.md) defines the core terms and acronyms (DOF, URDF, DH, OPW, AABB, …).

**Challenges** (`python -m exercises challenge`, rules summarised in [`exercises/README.md`](../exercises/README.md), full rules in [`exercises/challenges.py`](../exercises/challenges.py)) need
earlier chapters first:

- `fewest-checks` (fewest collision checks): after chapter 05;
- `shortest-path` (shortest joint-space path): after chapters 05–06;
- `fastest-trajectory` (shortest duration within the limits): after chapters 07–08.

**Ready-made class material:**

- **Interactive widgets** on the docs site, good for a projector or a lab warm-up:
    - a C-space twin of a 2-link arm (chapter 01);
    - the Jacobian's velocity ellipse near a singularity (02);
    - the UR5 in 3D with its IK branches (02, 03);
    - edge checking that tunnels through a thin wall (04, 05);
    - an RRT / RRT-Connect / PRM stepper (05);
    - path smoothing with its collision fallback (06);
    - one path scrubbed through time under three timings (07);
    - a live TOPP-RA phase plane (08), and TOPP-RA's grid of LPs (appendix A2);
    - Ruckig against TOPP-RA for any jerk limit (09);
    - a tracking controller: feedforward, feedback and latency (10).
- **Narrated videos** of under a minute, with captions and transcripts, one for each chapter and the capstone, on the
  [course videos site](https://autonomics-labs.github.io/arm-planning-videos/). Each chapter's "Run it" links its clip.
- **Quiz questions:** chapters 01–10 and A3 end with 3–6 "Check your understanding" questions with hidden answers,
  aimed at the usual misconceptions. Use them as warm-up or clicker questions.

---

## A 4-week module

For an intensive unit inside a larger robotics course: about 3 hours of class plus 4–6 hours of homework per week.

| Week | Read | Run in class | Homework (auto-checked) | Challenge |
|---|---|---|---|---|
| 1. Spaces and kinematics | 00, 01, 02, 03 | Lab setup (below); notebooks 01–02; demo 03 | Exercises 01, 02, 03 | — |
| 2. Collision and planning | 04, 05 (A3 optional) | Notebooks 04–05; `05_compare_planners.py`; the "Break it" boxes in 04 and 05 | Exercises 04, 05 | Open `fewest-checks` and `shortest-path` |
| 3. From path to trajectory | 06, 07, 08, 09 | Demo 07 (`--mode`, `--shortcut-iterations`); notebooks 08–09 | Exercises 06, 07, 08, 09 | Open `fastest-trajectory`; planning challenges due |
| 4. Execution, wrap-up | 10, 12 (A1, A2 optional) | Demo 10 with `--no-feedforward`, `--waypoint-dt`, `--latency` | Exercise 10; final project ([the optional capstone](capstone.md) fits) or quiz | Timing challenge due |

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
| 5 | 05 Sampling-based planning (A3 as reading) | Notebook 05; `05_compare_planners.py`; seeds, step size, goal bias | Exercise 04 |
| 6 | 06 Path smoothing | Notebook 06; demo 07 with `--shortcut-iterations 0` vs default | Exercise 05; open the planning challenges |
| 7 | 07 Path vs trajectory | Notebook 07; demo 07 `--mode stop_at_waypoints` vs smooth | Exercise 06 |
| 8 | 08 TOPP-RA (A2 as reading) | Notebook 08; the `GRID_STEP` "Break it" | Exercise 07; planning challenges due; open `fastest-trajectory` |
| 9 | 09 Ruckig vs TOPP-RA | Notebook 09; demo 09 with `--j-max` | Exercises 08, 09 |
| 10 | 10 Controllers and execution, 12 To a production robot (A1 as reading) | Notebook 10; demo 10's flags; project presentations | Exercise 10; timing challenge and final project due |

---

## Suggested graded assignments

**Be aware before you grade:** the reference solutions are public in
[`exercises/solutions/`](../exercises/solutions) (and `python -m exercises check NN --solutions` runs them). That
is deliberate for self-learners, but it means a passing exercise proves completion, not understanding. Weight the
auto-checked part lightly and grade understanding through predictions, explanations and the challenges. The kit
explains [why the solutions stay public and what to grade instead](../instructor/README.md#6-the-answers-are-public-what-to-grade).

### 1. Exercises (auto-graded completion, ~20 %)

Students edit `exercises/chNN_*.py` and run `python -m exercises check NN`. The command exits with **0 when every
check passes** and 1 otherwise. Untouched stubs are reported as *waiting*, not as errors.

To grade a class, use the kit's grader. It runs the same checker, but only on each student's own exercise files,
inside a clean copy of the course, so changed checks or test settings in a student's repo don't count:

```bash
python tools/grade_class.py --course path/to/course --chapters 05,06 --csv grades.csv submissions/*/
```

A chapter scores full points only when every check passes. An untouched stub (reported as *waiting*) and a failing
check both score 0. Copied or imported solutions are flagged for a conversation, not penalised. See
[Grade at the deadline](../instructor/README.md#3-grade-at-the-deadline) for collecting the repos and what the grader
can and can't detect.

**Class variants, plainly.** Grade on a class variant you pick at grading time (`--class-seed N`):
- **What they stop:** an answer that memorised the public checks' inputs.
- **What they don't stop:** a copied reference solution, or a determined student whose code detects the variant or
  switches it off. Their code runs alongside the checks, and the grader only flags such code; it can't prove a pass
  is honest.
- **What to grade with them:** read the flags first, add a short oral check on one function, and give real weight to
  the capstone, scored on scenes you pick. The kit's [section 6](../instructor/README.md#6-the-answers-are-public-what-to-grade)
  has the details.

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
shortcut. The kit's [lab handouts](../instructor/README.md#5-lab-handouts) are this journal, ready to print.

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

Scoring runs the students' own code, so score submissions in a throwaway container (`make test`-style, see Lab
setup) or a separate account, not on your own login.

### 4. Final project (~35 %), pick one

- **The capstone.** Pick, carry and place a cup (`python -m exercises capstone`, [rules](capstone.md)): about 2–3 h,
  scored against par on seeded scene variants. For a project grade, ask for the no-spill badge (the cup tilts at most
  10° on every seed) and a one-page write-up of which stage cost the most time.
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
| **Browser (beta)** | No install and no accounts: Chromebooks, school networks that block Google, a first session | the "Run in your browser (beta)" badge on chapters 01–07 and 10 |
| **Colab** | No install, when every student has a Google account | the "Open in Colab" badge on each notebook (all ten) |

**pip:** follow [chapter 00](00_setup.md). It covers the Python versions, the install extras and Windows (WSL2 or
Docker). For a lab, install with `.[all,notebooks]` so Jupyter is there too.

**Docker:** see [`docker/README.md`](../docker/README.md). The [Makefile](../docker/Makefile) wraps it as `make build`,
`make up`, `make shell`; `make demo` and `make test` run in a throwaway container, so `make up` isn't needed. To see
Meshcat from Docker, start the container (`make up`, then `make shell`) and run a demo there. The viewer listens on
port 7000 inside the container, which docker-compose maps to **7001** on the host: open
http://localhost:7001/static/, not the URL the demo prints (that one is the container's).

**Browser (beta):** Python runs inside the page, so nothing is installed and nobody signs in, and everything it loads
comes from the course site itself (no Google, no Colab). Notebooks 01–07 and 10 run there; 08 and 09 need Colab or an
install (they use Ruckig and TOPP-RA's own solver, which have no browser build). The first visit downloads about
55 MB, cached after that: on a shared lab network, open one notebook on each machine before class. A student's edits
stay in that browser (File → Download keeps a copy). The beta is shared by every release, so it runs the current
course, not the one your term is pinned to.

**Colab:** each notebook's first cell installs the package from GitHub when it detects Colab (about a minute).
The notebooks run fully there. The Meshcat demos (00, 03, 05_planners_meshcat) open a browser 3D viewer and are
meant for a local install; their `--headless` mode prints results without it. The badges open the `master` branch,
so open one notebook in Colab yourself before the first class.

**Remote machines and JupyterHub:** the Meshcat viewer is a web page served by the machine that runs the demo. On a
remote lab server, forward the port in the printed URL (7000 unless it's taken), e.g.
`ssh -L 7000:localhost:7000 user@host`, and open that URL. On JupyterHub,
use `--headless`, the notebooks, or the docs-site widgets instead.

**The docs site** (https://autonomics-labs.github.io/arm-planning-is-not-magic/) renders every chapter and notebook,
and embeds an interactive widget in every chapter from 01 to 10, with no install. It makes a good projector companion in lectures.

**Verify each machine (2 minutes):**

```bash
python demos/00_start_here.py --headless     # plans, smooths and times a UR5 motion; exits 0
python -m exercises list                     # lists chapters 01-11 (11 is optional), A1 and the capstone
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
in the sidebar that produces APA and BibTeX. Please cite the release you used.

On slides or handouts adapted from the course, a line such as *"Adapted from Arm Planning Is Not Magic (S. Khan,
MIT License), github.com/autonomics-labs/arm-planning-is-not-magic"* is enough.

## Tell us how it went

- **Questions about a chapter:** GitHub Discussions, in the **Lessons** category.
- **A bug or a wrong number:** an issue.
- **You taught with it:** post in **Show and tell**. Your syllabus or assignment variants help the next instructor.

---

**Back to:** [the course](../README.md) · [Setup](00_setup.md) · [Exercises](../exercises/README.md)
