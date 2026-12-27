# Sampling-Based Planning (Why Randomness Wins)

> Building the forbidden region of a 6-joint arm explicitly is hopeless.
> Sampling-based planners never build it: they only ask a collision checker yes-or-no questions. That is why **they dominate robotics**.

## At a glance

- You will explain why uniform joint grids fail exponentially in 6-DOF C-space ($`N^d`$) and what probabilistic completeness guarantees instead.
- You will compare single-tree RRT (Voronoi bias), RRT-Connect, RRT*, and PRM across exploration speed, path optimality, and multi-query reuse.
- You will implement `nearest()` and `steer()` in [`exercises/ch05_sampling_based_planning.py`](../exercises/ch05_sampling_based_planning.py) and beat the baseline planner in [`exercises/my_challenges.py`](../exercises/my_challenges.py).
- **Time:** ~25 min reading + ~20 min notebook. **Prerequisites:** [04 Collision Checking](04_collision_checking.md).

[Watch the 20-second clip](https://autonomics-labs.github.io/arm-planning-videos/#05-sampling-based-planning): *RRT and a narrow passage*, narrated, with captions.

---

## 1. The Planning Problem (Restated Precisely)

Given:

* A start configuration $`q_{start} \in \mathcal{C}_{free}`$
* A goal configuration $`q_{goal} \in \mathcal{C}_{free}`$
* A collision checker

Find a continuous path:

```math
q(s), \quad s \in [0, 1]
```

Such that:

* $`q(0) = q_{start}`$
* $`q(1) = q_{goal}`$
* $`q(s) \in \mathcal{C}_{free}`$ for all $`s \in [0, 1]`$

Nothing more is required. ($`s`$ is a path parameter, not time; time only enters in [Chapter 7](07_path_vs_trajectory.md).)

---

## 2. Why Grid-Based Planning Fails

A tempting idea:

* Discretize C-space
* Run **A\*** or **Dijkstra**

### The dimensionality problem

If each joint is discretized into $`N`$ values across $`d`$ degrees of freedom:

```math
\text{states} = N^d
```

| DOF | N=100 | States |
| --- | ----- | ------ |
| 2   | 100²  | 10⁴    |
| 6   | 100⁶  | 10¹²   |

> You cannot even *store* the grid for real robots.

This is the **curse of dimensionality**.

---

## 3. The Key Insight: You Never Need the Whole Map

Sampling does not need free space to be large; it needs it to be *findable*. On this UR5, about 79 % of uniformly
sampled configurations are invalid (73 % from the floor and self-collision alone, before any obstacle is added), and
sampling still works: each sample costs one collision check, and nothing ever has to enumerate or store
$`\mathcal{C}_{obs}`$.

Instead of enumerating space:

> **Sample it.**

Random sampling:

* Avoids exponential memory growth: only the samples you keep are stored
* Spends collision checks only where the search actually goes

---

## 4. Sampling-Based Planning in One Sentence

> Build a graph or tree by randomly sampling valid configurations and connecting them locally.

Everything else is a detail.

---

## 5. Probabilistic Completeness (The Critical Guarantee)

Sampling-based planners are:

> **Probabilistically complete**

Meaning: if a path with some positive clearance exists, the probability of finding it approaches 1 as the number of
samples grows (Kavraki et al. 1998; LaValle 2006, §5.4). Two catches:

* A narrow passage makes "eventually" arbitrarily long, and a passage of zero width is never found.
* A real planner stops at its iteration or time budget, so "no path found" never proves that no path exists.

They are **not**:

* Deterministically complete
* Guaranteed to find a path quickly

This tradeoff is intentional.

---

## 6. Rapidly-Exploring Random Trees (RRT)

### Core idea

Grow a tree outward from the start:

1. Sample a random configuration $`q_{rand}`$
2. Find nearest tree node $`q_{near}`$
3. Steer toward $`q_{rand}`$
4. Add the new node if it and the edge to it are collision-free. The edge is checked at points every `edge_step`
   rad (0.1 rad by default), so "free" means free at every point checked: a thin obstacle between two of them is
   never seen ([chapter 04, section 8](04_collision_checking.md#8-resolution-interpolation-and-lies)).

### Visualization

```
q_start ●───●───●───●
             \      \
              ●      ●
```

RRT naturally:

* Explores large spaces quickly
* Pushes toward unexplored regions

That push is called **Voronoi bias**. Split C-space into one region per tree node: every point belongs to the node it is closest to (its *Voronoi cell*). A uniform random sample lands in a cell with probability proportional to the cell's size, and the tree then extends *that* node. Nodes on the frontier own huge, empty cells, so they get picked far more often than nodes buried inside the tree. No Voronoi diagram is ever computed; "nearest node to a uniform sample" does it for free.

---

## 7. RRT Strengths and Weaknesses

### Strengths

* Fast in open space
* Explores without any map of the obstacles
* Simple to implement

### Weaknesses

* Paths are jagged
* Not optimal
* Sensitive to step size
* Struggles in narrow passages: a uniform sample rarely lands inside one, so the tree can take a very long time to
  find its way through. This is the classic weakness of every uniform-sampling planner (Hsu et al. 2006).

This leads to variants.

---

## 8. RRT* and Asymptotic Optimality

RRT* modifies RRT by:

* Rewiring the tree
* Minimizing path cost

Guarantee (Karaman & Frazzoli 2011):

> As samples → ∞, the solution cost → optimal (*asymptotic* optimality)

That guarantee needs the rewiring radius to shrink like $`(\log n / n)^{1/d}`$ as the tree gets $`n`$ nodes in $`d`$
dimensions: slowly enough that the number of neighbours inside it still grows like $`\log n`$. This repo's
teaching `rrt_star` uses a fixed radius ($`1.3 \times`$ the step) and at most 5 neighbours, to keep each iteration cheap
in 6-D. It improves paths, but it is *not* asymptotically optimal. OMPL's `RRTstar` uses the proper radius.

Cost:

* More collision checks
* Slower convergence

In practice:

* Often stopped early
* Followed by smoothing

> [!NOTE]
> **How far from optimal? Demo 00, measured.**
>
> Demo 00 turns the base by 90° (1.571 rad) and moves no other joint, but the slab blocks that straight move over
> 86 % of its length. So the shortest collision-free path lies between 1.571 rad and the shortest one found, 1.86 rad.
> Joint-space path lengths straight from each planner, before smoothing (one laptop; OMPL's time budgets depend on
> the machine):
>
> | Planner and budget | Path length |
> |---|---|
> | This repo's `rrt_star`, as in the README's animation: it stops 50 iterations after its first path | 5.2–9.9 rad, median 7.11 (seeds 1–5) |
> | The same, refining for all 40,000 iterations (about 22 s) | 4.5–6.3 rad, median 4.85 |
> | The same in the ±π box, with no 5-neighbour cap | 3.3–3.8 rad, median 3.47 |
> | OMPL `RRTstar`, 1–60 s (10 runs) | a path in only 4 runs, 4.0–14.0 rad |
> | OMPL `InformedRRTstar`, 60 s | 2.01 rad (no path within 20 s in 8 of 9 runs) |
> | OMPL `BITstar`, 5 s / 20 s | 2.44–2.49 / 2.30–2.59 rad (3 seeds) |
> | Shortest found: Informed RRT\*'s path, then point shortcuts ([chapter 06](06_path_smoothing.md#when-no-two-waypoints-can-see-each-other)) | 1.86 rad |
>
> Two things keep RRT\* far from optimal here:
>
> - **This repo's version stops early.** On the README's seed it found its path at iteration ~25,950 and stopped at
>   25,997. Rewiring shortened it by exactly 0.
> - **Uniform samples refine slowly in 6-D**, in either RRT\*. Informed RRT\* and BIT\* sample only where a
>   shorter path could still be, once they have one.
>
> Smoothing does much of the rest: point shortcuts take the README's RRT\* path from 6.05 to 2.88 rad, without
> changing its route. The quickest path found by these planners with waypoint shortcuts alone was Informed RRT\*'s
> (2.06 rad, 2.43 s); with point shortcuts and rounded corners, the README's RRT reaches 2.33 s (2.09 rad) on its
> seed 1.

---

## 9. Probabilistic Roadmaps (PRM)

PRM builds a **graph**, not a tree:

1. Sample many valid configurations
2. Connect nearby samples
3. Reuse the roadmap for many queries

This repo's `prm` is a *Lazy* PRM (Bohlin & Kavraki 2000). It connects each milestone to its 12 nearest neighbours
without checking those edges, and collision-checks only the edges of the path A\* proposes, dropping blocked ones and
searching again. It builds a fresh roadmap on every call, so it demonstrates the idea, not multi-query reuse.

### Visualization

```
●──●──●
|  |  |
●──●──●
```

PRM works best when:

* Environment is mostly static
* Many planning queries are needed

<planner-stepper data-preset="chapter05"><img src="figures/05_sampling_planners.png" alt="Four panels on the same 2-joint C-space with two curved C-obstacle bands: the RRT tree, the two RRT-Connect trees, the RRT* tree with its rewired edges, and the lazy PRM's sampled milestones, each with its path from the start to the goal and its length, node count and collision checks in the title. A key below names every colour."></planner-stepper>

*What to notice: on the identical 2-DOF C-space problem, RRT pushes outward into empty space via Voronoi bias, RRT-Connect grows two trees toward each other, RRT\* rewires parents to shorten path cost, and Lazy PRM samples milestones, then collision-checks only the edges along the path A\* proposes (its unchecked roadmap edges are not drawn).*
A C-obstacle band that leaves one edge returns on the opposite edge (the matching arrowheads): −π and +π are the same angle (*Torus* in the [glossary](glossary.md)). These planners still treat the square as a box, so no tree edge crosses from one side to the other.

---

## 10. From-Scratch Reference vs. OMPL (Production)

This repo pairs two planner implementations behind the same C-space API (`JointStateSpace`):

* **From-scratch NumPy (`planners/scratch.py`):** readable implementations of `rrt`, `rrt_connect`, `rrt_star`, and `prm` built directly on `JointStateSpace.sample_uniform`, `distance`, `interpolate`, and `discretize`, with an optional `on_event(kind, data)` hook for visualization.
* **OMPL (`planners/ompl.py`):** production C++ implementations (`RRT`, `RRT-Connect`, `RRT*`, `PRM`, `KPIECE1`, `BKPIECE1`) wrapped for speed comparison in `demos/05_compare_planners.py`. OMPL checks an edge only every *longest valid segment* (by default 1 % of the space's extent, about 0.3 rad here), so `OMPLPlanner` sets it to `edge_step=0.05` rad, the resolution `smooth_path` re-checks at: with the default, 1 to 5 of every 20 demo 00 paths passed through the slab. The from-scratch planners check every 0.1 rad by default (`edge_step`), half as often, so the two backends' check counts and times are not like for like.

OMPL provides:

* RRT, RRT\*, PRM, PRM\*, BIT\*, KPIECE, etc. (EST is in OMPL's C++ library but not in its pip-wheel Python bindings)
* Abstract interfaces for:

  * Sampling
  * Distance metrics
  * Collision checking

OMPL's *geometric* planners, the ones this repo uses, do **not**:

* Know about robots
* Handle trajectories
* Enforce dynamics

> OMPL's geometric planners solve the *geometric* problem only.

OMPL also has kinodynamic planners in `ompl::control` (for example SST and a control-space RRT) that plan with a
dynamics model, but they are beyond this course.

---

## 11. Why Planners Don’t Care About Time

A planner returns a piecewise-linear path in $`\mathcal{C}`$, not in configuration-time space
(C-space plus a time axis, $`\mathcal{C} \times \mathbb{R}`$): it ignores velocity, acceleration and torque by design.
[Chapter 06](06_path_smoothing.md) shortens and smooths that path, and [chapter 07](07_path_vs_trajectory.md) adds
time once the geometry is fixed.

---

## 12. Takeaway

> Sampling-based planners trade certainty for scalability.

They work because:

* They replace an explicit model of $`\mathcal{C}_{obs}`$, which grows exponentially with the dimension, with a
  collision-check oracle
* Each check is cheap compared to that model, and the search only checks where it goes

Randomness is not a hack.
It is the solution.

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/05_rrt_step_by_step.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/05_rrt_step_by_step.ipynb) *(the first visit downloads about 55 MB)*

Step through tree growth visually in [`notebooks/05_rrt_step_by_step.ipynb`](../notebooks/05_rrt_step_by_step.ipynb):

```bash
pip install -e ".[notebooks]"   # once: Jupyter and the notebook extras
jupyter notebook notebooks/05_rrt_step_by_step.ipynb
```


Then benchmark the readable NumPy algorithms (`planners/scratch.py`) side-by-side against OMPL C++ (`planners/ompl.py`), or overlay their 6-DOF paths in the 3D viewer:

```bash
python demos/05_compare_planners.py --backend both
python demos/05_compare_planners.py --backend scratch
python demos/05_planners_3d.py --execute
```

### Reading a planner comparison

A table that ranks planners holds for **one problem, one set of settings and the seeds it ran**, and for nothing more.
A planner's step (OMPL calls it *range*), its goal bias, its iteration or time budget, RRT\*'s rewiring radius, and
how finely it checks edges can each change the order. One seed is one random draw: the README's hero shows RRT
with the shortest motion on seed 1 (2.33 s of execution after smoothing and TOPP-RA timing), but over 30 seeds of the
same problem it had the shortest motion on only 9, and RRT-Connect on 11 — while RRT-Connect's median planning time
was ~7 ms against ~210 ms for RRT.

**Joint length is not tool length.** Every length in these tables, and on the README's animation, is the path's
length in joint space: radians, all joints together. The viewer draws something else, the path of the tool, and the
two don't rank the planners the same way. In the README's race (seed 1), with each path smoothed by the default
`smooth_path` (waypoint shortcuts only):

| Planner | Joint-space length | Tool travel |
|---|---|---|
| RRT\* | 6.65 rad | 1.97 m |
| RRT-Connect | 9.51 rad (43 % more) | 2.06 m (5 % more) |
| RRT | 9.02 rad | 4.34 m (twice RRT-Connect's) |

A big swing of the wrist moves the tool hardly at all, while a small turn of the base swings it a long way. The
animation itself shortcuts every path between points on it ([chapter 06](06_path_smoothing.md#when-no-two-waypoints-can-see-each-other)),
which leaves all four between 0.95 and 1.02 m of tool travel. Even then the orders differ: RRT's path is the shortest
in joint space (2.09 rad), RRT-Connect's the shortest for the tool.

So `demos/05_compare_planners.py` runs each planner on several seeds (`--runs`), reports the median and the spread,
and prints under its table the settings each planner ran with. Read those before the ranking. On demo 05's problem,
for example, OMPL's RRT\* keeps shortening its path until its time limit, while the from-scratch RRT\* stops 50
iterations after its first path, and the from-scratch planners check edges half as often as OMPL's. A planner that
"wins" a comparison wins it for those settings.

**Why demo 05 plans in a ±π box.** Five UR5 joints may turn ±2π, so every arm pose appears at up to 2⁵ = 32 points of
the URDF's joint box. A single tree spends most of its uniform samples on those wrapped-around copies: in demo 05's
scene, OMPL RRT\* found no path in 7 of 10 runs even with 10 s. Both demo 05 scripts therefore plan in the ±π box
(`UR5OneTurn`): the same poses, a 32× smaller box, and RRT\* solves 10 of 10 within 1 s. Bidirectional RRT-Connect
solves either box in well under 0.1 s. Demo 00, the Break it below and the exercises keep the URDF's full ±2π limits.

Two parts of this chapter are interactive on the
[course website](https://autonomics-labs.github.io/arm-planning-is-not-magic/latest/05_sampling_based_planning/) (GitHub shows
a still figure or a note instead). The figure in section 9 becomes a planner stepper: step RRT, RRT-Connect, RRT\*
and PRM one event at a time, with the collision-check counter and RRT\* rewires visible. The widget below shows why
edge checks need a fine resolution (Break it 2): drag the edge step and watch a coarse check pass straight through a
thin obstacle.

<edge-tunnel data-edge-step="0.5"><em>Interactive edge-check widget: open this chapter on the course website to use it.</em></edge-tunnel>

> [!TIP]
> **Break it.** Change ONE planner knob at a time on a UR5 with a `6 cm` slab `Box([0.24, 0.27, 0.4], [0.4, 0.06, 0.3])` blocking the straight path between `q0 = [0, -pi/2, pi/2, -pi/2, -pi/2, 0]` and `q1 = [pi/2, -pi/2, pi/2, -pi/2, -pi/2, 0]`.
>
> 1. **Change:** Set `goal_bias=1.0` instead of the snippet's `0.1` (`rrt`'s default is `0.2`) in `planners.scratch.rrt(..., max_iters=500, seed=1)`. **Predict:** What happens when every single sample aims straight at `q_goal`? **Then run:**
>    ```bash
>    python -c '
>    import numpy as np
>    from core.collision_manager import Box, ShapeCollisionManager
>    from core.robot_model import UR5RobotModel
>    from core.state_space import JointStateSpace
>    from planners.scratch import rrt
>    robot = UR5RobotModel()
>    robot.set_collision_manager(ShapeCollisionManager(robot, shapes=[Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3]))]))
>    space = JointStateSpace(robot)
>    q0 = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
>    q1 = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
>    print("goal_bias=0.1:", rrt(space, q0, q1, step_size=0.35, goal_bias=0.1, max_iters=500, seed=1)[1])
>    print("goal_bias=1.0:", rrt(space, q0, q1, step_size=0.35, goal_bias=1.0, max_iters=500, seed=1)[1])
>    '
>    ```
>    **You should see:** `goal_bias=0.1` solves in `49` iterations (`nodes: 29`, `collision_checks: 138`), while `goal_bias=1.0` hits the slab on all `500` iterations (`nodes: 1`, `collision_checks: 502`) and fails—without uniform samples, Voronoi exploration disappears.
>
> 2. **Change:** Coarsen `edge_step=2.0` (bigger than the `1.57 rad` distance between `q0` and `q1`) in `ScratchPlanner(space, "RRT", seed=1, edge_step=2.0)`. **Predict:** Does `RRT` route around the `6 cm` slab? **Then run:**
>    ```bash
>    python -c '
>    import numpy as np
>    from core.collision_manager import Box, ShapeCollisionManager
>    from core.robot_model import UR5RobotModel
>    from core.state_space import JointStateSpace
>    from planners import ScratchPlanner
>    robot = UR5RobotModel()
>    robot.set_collision_manager(ShapeCollisionManager(robot, shapes=[Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3]))]))
>    space = JointStateSpace(robot)
>    q0 = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
>    q1 = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
>    path = ScratchPlanner(space, "RRT", seed=1, edge_step=2.0).plan(q0, q1)
>    print("waypoints:", len(path), "midpoint valid:", space.is_valid(0.5 * (path[0] + path[1])))
>    '
>    ```
>    **You should see:** `waypoints: 2 midpoint valid: False` — it returns the direct segment `[q0, q1]` immediately (`3` checks total), tunneling straight through the obstacle!

---

## Check yourself

1. **Unit checks:** Implement `nearest()` and `steer()` in [`exercises/ch05_sampling_based_planning.py`](../exercises/ch05_sampling_based_planning.py) and run:
   ```bash
   python -m exercises check 05
   ```
2. **Challenges (`fewest-checks` & `shortest-path`):** Once the unit checks pass, open [`exercises/my_challenges.py`](../exercises/my_challenges.py) and improve `plan(state_space, q_start, q_goal)` (starter uses single-tree `ScratchPlanner(state_space, "RRT", ...)` with about `6300` checks and `12.1 rad` length). Score against par (`418` checks, `9.48 rad`, each the median of 3 scene variants)—hint: try a bidirectional planner, adjust `step_size`, or shortcut the result while still surviving `0.02 rad` re-verification:
   ```bash
   python -m exercises challenge
   ```

<details>
<summary>1. Why does a uniform 6-DOF joint grid fail even at a coarse spacing of 100 bins per joint?</summary>

A 100-bin grid across 6 joints has $`100^6 = 10^{12}`$ states. Even at a microsecond per state that is 11.6 days of checking, and at this repo's real cost of about 20–90 µs per collision check it is most of a year to about three years, before any search has started. Sampling-based planners only check configurations along the random extensions they actually make.
</details>

<details>
<summary>2. What does "Voronoi bias" mean in RRT without explicitly computing a Voronoi diagram?</summary>

A random uniform sample is more likely to land inside large unexplored regions, so the tree node bordering that region becomes `nearest` most often and pulls new branches into empty space automatically.
</details>

<details>
<summary>3. If RRT finds a path on seed=1, why does RRT* spend extra collision checks rewiring the tree afterward?</summary>

Vanilla RRT stops as soon as any feasible path reaches the goal, leaving detours intact; RRT* checks nearby nodes within a neighborhood radius and rewires parent pointers whenever a shorter collision-free path exists. With a rewiring radius that shrinks like $`(\log n / n)^{1/d}`$ (so the number of neighbours still grows like $`\log n`$) this converges toward the optimal length (this repo's teaching version uses a fixed radius, so it only improves the path).
</details>

<details>
<summary>4. Why does `demos/05_compare_planners.py` pass an explicit `seed` to scratch planners and note per-process seeding for OMPL?</summary>

Sampling-based planners are stochastic, so individual runs vary; fixing per-run `np.random.default_rng(seed)` makes `planners/scratch.py` reproducible across calls, while OMPL's global C++ `ou.RNG.setSeed` honors a seed only once per process before the first RNG instance is constructed.
</details>

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Does RRT handle narrow passages well?</strong></summary>

**No, it is the classic weakness.** A uniform sample rarely lands inside a narrow passage, so the tree can take a very long time to find its way through. Bidirectional search, bridge sampling or a biased sampler help (Hsu et al., 2006).

</details>

<details>
<summary><strong>Once RRT* has found a path, is that path optimal?</strong></summary>

**No.** RRT* is *asymptotically* optimal: with a rewiring radius that shrinks like $`(\log n / n)^{1/d}`$, so the number of neighbours still grows like $`\log n`$, the path converges to the optimum as samples go to infinity. Any finite run is an approximation, and this repo's `rrt_star` uses a fixed radius, so it only improves the path.

</details>

<details>
<summary><strong>"Probabilistically complete" means the planner finds a path if one exists. True?</strong></summary>

**Only in the limit.** The probability of finding a path (with some clearance) tends to 1 as time goes to infinity. In finite time it may fail, and it can never prove that no path exists.

</details>

<details>
<summary><strong>Is free space usually most of C-space?</strong></summary>

**Not here.** On this UR5 about 79 % of uniform samples are invalid with demo 00's obstacles. Sampling works anyway because it never has to enumerate C_obs: each sample costs one collision check.

</details>

<details>
<summary><strong>Is this repo's PRM a roadmap you build once and reuse?</strong></summary>

**No.** The concept is multi-query, but `planners/scratch.py` implements a Lazy PRM that builds a fresh roadmap on every call and checks edges only along the candidate paths it tries.

</details>

---

## Exercises

1. **Planner variance.** Run `demos/05_compare_planners.py` (try `--backend both` to compare NumPy vs. OMPL) and note which planner is fastest. Run it several times with different `--seed` values (`--seed 1`, `--seed 2`, ...). Does the ranking change? Why? What property of sampling-based planners causes this non-determinism, and why does fixing the seed make benchmarks reproducible?

2. **PRM in dynamic environments.** Classic PRM builds a roadmap once and reuses it for many queries (this repo's Lazy PRM rebuilds it per call, but imagine keeping it). Describe specifically what breaks if you use a prebuilt PRM roadmap after an obstacle has moved into the scene. Which part of the roadmap becomes invalid? Would a partial invalidation strategy (mark affected edges, replan only those) be correct? What would it cost?

3. **Counting collision checks.** Open `planners/scratch.py`. Notice how `_is_valid()` increments `stats["collision_checks"]` (exposed as `planner.collision_checks` on `ScratchPlanner` and returned in `stats` by `rrt`/`rrt_connect`/`rrt_star`/`prm`). Add a second counter for `sample_uniform` calls (or failed vs. passing edge checks). Run two planning problems — one easy (open space) and one hard (the obstacle scene in `demos/00_start_here.py`). How do the counts differ? What does this tell you about where planning time is spent?

4. **Step size and edge resolution sensitivity.** RRT's `step_size` controls how far the tree extends toward each random sample, while `edge_step` (passed to `JointStateSpace.discretize()`) controls how densely each edge is collision-checked. In `planners/scratch.py` (`ScratchPlanner` / `rrt`) and `planners/ompl.py` (`OMPLPlanner(..., step_size=...)`), double and halve `step_size`, then compare waypoint count, path length, and planning time. Then try a coarse `edge_step=1.0` in a cluttered scene: what happens geometrically when `edge_step` exceeds obstacle thickness?

---

**Previous:** [04 Collision Checking](04_collision_checking.md) · **Next:** [06 Path Smoothing](06_path_smoothing.md)
