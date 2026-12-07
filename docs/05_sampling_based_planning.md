# Sampling-Based Planning (Why Randomness Wins)

> If collision checking were free, motion planning would be trivial.
> Because it isn’t, **sampling-based planners dominate robotics**.

This document explains *why* classical planning fails in high-dimensional configuration spaces and how algorithms like **RRT**, **RRT-Connect**, **RRT\***, and **PRM** exploit randomness to make planning feasible.

## At a glance

- You will explain why uniform joint grids fail exponentially in 6-DOF C-space ($N^d$) and what probabilistic completeness guarantees instead.
- You will compare single-tree RRT (Voronoi bias), RRT-Connect, RRT*, and PRM across exploration speed, path optimality, and multi-query reuse.
- You will implement `nearest()` and `steer()` in [`exercises/ch05_sampling_based_planning.py`](../exercises/ch05_sampling_based_planning.py) and beat the baseline planner in [`exercises/my_challenges.py`](../exercises/my_challenges.py).
- **Time:** ~25 min reading + ~20 min notebook. **Prerequisites:** [04 Collision Checking](04_collision_checking.md).

---

## 1. The Planning Problem (Restated Precisely)

Given:

* A start configuration $q_{start} \in \mathcal{C}_{free}$
* A goal configuration $q_{goal} \in \mathcal{C}_{free}$
* A collision checker

Find a continuous path:

$$
q(t), \quad t \in [0, 1]
$$

Such that:

* $q(0) = q_{start}$
* $q(1) = q_{goal}$
* $q(t) \in \mathcal{C}_{free}$ for all $t \in [0, 1]$

Nothing more is required.

---

## 2. Why Grid-Based Planning Fails

A tempting idea:

* Discretize C-space
* Run **A\*** or **Dijkstra**

### The dimensionality problem

If each joint is discretized into $N$ values across $d$ degrees of freedom:

$$
\text{states} = N^d
$$

| DOF | N=100 | States |
| --- | ----- | ------ |
| 2   | 100²  | 10⁴    |
| 6   | 100⁶  | 10¹²   |

> You cannot even *store* the grid for real robots.

This is the **curse of dimensionality**.

---

## 3. The Key Insight: Most Space Is Empty

In high-dimensional C-space:

* Obstacles occupy a small fraction of volume
* Free space is vast but oddly shaped

Instead of enumerating space:

> **Sample it.**

Random sampling:

* Avoids exponential memory growth
* Focuses computation where needed

---

## 4. Sampling-Based Planning in One Sentence

> Build a graph or tree by randomly sampling valid configurations and connecting them locally.

Everything else is a detail.

---

## 5. Probabilistic Completeness (The Critical Guarantee)

Sampling-based planners are:

> **Probabilistically complete**

Meaning:

* If a path exists
* The probability of finding it approaches 1 as time → ∞

They are **not**:

* Deterministically complete
* Guaranteed to find a path quickly

This tradeoff is intentional.

---

## 6. Rapidly-Exploring Random Trees (RRT)

### Core idea

Grow a tree outward from the start:

1. Sample a random configuration $q_{rand}$
2. Find nearest tree node $q_{near}$
3. Steer toward $q_{rand}$
4. Add the new node if collision-free

### Visualization

```
q_start ●───●───●───●
             \      \
              ●      ●
```

RRT naturally:

* Explores large spaces quickly
* Pushes toward unexplored regions

---

## 7. RRT Strengths and Weaknesses

### Strengths

* Extremely fast
* Handles narrow passages reasonably well
* Simple to implement

### Weaknesses

* Paths are jagged
* Not optimal
* Sensitive to step size

This leads to variants.

---

## 8. RRT* and Asymptotic Optimality

RRT* modifies RRT by:

* Rewiring the tree
* Minimizing path cost

Guarantee:

> As samples → ∞, solution → optimal

Cost:

* More collision checks
* Slower convergence

In practice:

* Often stopped early
* Followed by smoothing

---

## 9. Probabilistic Roadmaps (PRM)

PRM builds a **graph**, not a tree:

1. Sample many valid configurations
2. Connect nearby samples
3. Reuse the roadmap for many queries

### Visualization

```
●──●──●
|  |  |
●──●──●
```

PRM works best when:

* Environment is mostly static
* Many planning queries are needed

![Comparison of RRT, RRT-Connect, RRT*, and PRM trees and roadmaps on the same 2-DOF C-space problem](figures/05_sampling_planners.png)

*What to notice: on the identical 2-DOF C-space problem, RRT pushes outward into empty space via Voronoi bias, RRT-Connect grows two trees toward each other, RRT\* rewires parents to shorten path cost, and PRM caches a reusable graph.*

---

## 10. From-Scratch Reference vs. OMPL (Production)

This repo pairs two planner implementations behind the same C-space API (`JointStateSpace`):

* **From-scratch NumPy (`planners/scratch.py`):** readable implementations of `rrt`, `rrt_connect`, `rrt_star`, and `prm` built directly on `JointStateSpace.sample_uniform`, `distance`, `interpolate`, and `discretize`, with an optional `on_event(kind, data)` hook for visualization.
* **OMPL (`planners/ompl.py`):** production C++ implementations (`RRT`, `RRT-Connect`, `RRT*`, `PRM`, `KPIECE1`, `BKPIECE1`) wrapped for speed comparison in `demos/05_compare_planners.py`.

OMPL provides:

* RRT, RRT*, PRM, PRM*, EST, BIT*, etc.
* Abstract interfaces for:

  * Sampling
  * Distance metrics
  * Collision checking

OMPL does **not**:

* Know about robots
* Handle trajectories
* Enforce dynamics

> OMPL solves the *geometric* problem only.

---

## 11. Why Planners Don’t Care About Time

Sampling-based planners operate in:

$$
\mathcal{C}
$$

Not configuration-time space:

$$
\mathcal{C} \times \mathbb{R}
$$

They ignore:

* Velocity
* Acceleration
* Torque

This is by design.

> Time comes *after* geometry.

---

## 12. Path Quality and Post-Processing

Planner output:

* A **piecewise-linear path** in joint space

Typical post-processing:

* Shortcutting
* Spline fitting
* Waypoint reduction

Still no timing yet.

---

## 13. Takeaway

> Sampling-based planners trade certainty for scalability.

They work because:

* Collision checking is expensive
* High-dimensional geometry is hostile

Randomness is not a hack.
It is the solution.

---

## 14. What Comes Next

We now have:

* A collision-free **path**, but a jagged one: a random walk with detours

Before adding time, we clean it up. Then comes the bigger missing piece: robots do not execute paths, they
execute **time-parameterized trajectories**.

> First: how do we make a raw path short and smooth without hitting anything?

---

## Run it

Step through tree growth visually in [`notebooks/05_rrt_step_by_step.ipynb`](../notebooks/05_rrt_step_by_step.ipynb):

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/05_rrt_step_by_step.ipynb)

Then benchmark the readable NumPy algorithms (`planners/scratch.py`) side-by-side against OMPL C++ (`planners/ompl.py`), or overlay their 6-DOF paths in Meshcat:

```bash
python demos/05_compare_planners.py --backend both
python demos/05_compare_planners.py --backend scratch --headless
python demos/05_planners_meshcat.py --execute
```

> [!TIP]
> **Break it.** Change ONE planner knob at a time on a UR5 with a `6 cm` slab `Box([0.24, 0.22, 0.4], [0.4, 0.06, 0.3])` blocking the straight path between `q0 = [0, -pi/2, pi/2, -pi/2, -pi/2, 0]` and `q1 = [pi/2, -pi/2, pi/2, -pi/2, -pi/2, 0]`.
>
> 1. **Change:** Set `goal_bias=1.0` instead of `0.1` in `planners.scratch.rrt(..., max_iters=500, seed=1)`. **Predict:** What happens when every single sample aims straight at `q_goal`? **Then run:**
>    ```bash
>    python -c '
>    import numpy as np
>    from core.collision_manager import Box, ShapeCollisionManager
>    from core.robot_model import UR5RobotModel
>    from core.state_space import JointStateSpace
>    from planners.scratch import rrt
>    robot = UR5RobotModel()
>    robot.set_collision_manager(ShapeCollisionManager(robot, shapes=[Box(np.array([0.24, 0.22, 0.4]), np.array([0.4, 0.06, 0.3]))]))
>    space = JointStateSpace(robot)
>    q0 = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
>    q1 = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
>    print("goal_bias=0.1:", rrt(space, q0, q1, step_size=0.35, goal_bias=0.1, max_iters=500, seed=1)[1])
>    print("goal_bias=1.0:", rrt(space, q0, q1, step_size=0.35, goal_bias=1.0, max_iters=500, seed=1)[1])
>    '
>    ```
>    **You should see:** `goal_bias=0.1` solves in `121` iterations (`nodes: 66`, `collision_checks: 319`), while `goal_bias=1.0` hits the slab on all `500` iterations (`nodes: 1`, `collision_checks: 502`) and fails—without uniform samples, Voronoi exploration disappears.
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
>    robot.set_collision_manager(ShapeCollisionManager(robot, shapes=[Box(np.array([0.24, 0.22, 0.4]), np.array([0.4, 0.06, 0.3]))]))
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
2. **Challenge leaderboard (`fewest-checks` & `shortest-path`):** Once the unit checks pass, open [`exercises/my_challenges.py`](../exercises/my_challenges.py) and improve `plan(state_space, q_start, q_goal)` (starter uses single-tree `ScratchPlanner(state_space, "RRT", ...)` with `7692` checks and `12.09 rad` length). Score against par (`297` checks, `8.06 rad`)—hint: try a bidirectional planner, adjust `step_size`, or shortcut the result while still surviving `0.02 rad` re-verification:
   ```bash
   python -m exercises challenge
   ```

<details>
<summary>1. Why does a uniform 6-DOF joint grid fail even at a coarse spacing of 100 bins per joint?</summary>

A 100-bin grid across 6 joints has $100^6 = 10^{12}$ states, so evaluating even a microsecond per state takes decades, whereas sampling-based planners only check configurations along reachable random extensions.
</details>

<details>
<summary>2. What does "Voronoi bias" mean in RRT without explicitly computing a Voronoi diagram?</summary>

A random uniform sample is more likely to land inside large unexplored regions, so the tree node bordering that region becomes `nearest` most often and pulls new branches into empty space automatically.
</details>

<details>
<summary>3. If RRT finds a path on seed=1, why does RRT* spend extra collision checks rewiring the tree afterward?</summary>

Vanilla RRT stops as soon as any feasible path reaches the goal, leaving detours intact; RRT* checks nearby nodes within a neighborhood radius and rewires parent pointers whenever a shorter collision-free path exists, converging toward optimal length over time.
</details>

<details>
<summary>4. Why does `demos/05_compare_planners.py` pass an explicit `seed` to scratch planners and note per-process seeding for OMPL?</summary>

Sampling-based planners are stochastic, so individual runs vary; fixing per-run `np.random.default_rng(seed)` makes `planners/scratch.py` reproducible across calls, while OMPL's global C++ `ou.RNG.setSeed` honors a seed only once per process before the first RNG instance is constructed.
</details>

---

## Exercises

1. **Planner variance.** Run `demos/05_compare_planners.py` (try `--backend both` to compare NumPy vs. OMPL) and note which planner is fastest. Run it several times with different `--seed` values (`--seed 1`, `--seed 2`, ...). Does the ranking change? Why? What property of sampling-based planners causes this non-determinism, and why does fixing the seed make benchmarks reproducible?

2. **PRM in dynamic environments.** PRM builds a roadmap once and reuses it for many queries. Describe specifically what breaks if you use a prebuilt PRM roadmap after an obstacle has moved into the scene. Which part of the roadmap becomes invalid? Would a partial invalidation strategy (mark affected edges, replan only those) be correct? What would it cost?

3. **Counting collision checks.** Open `planners/scratch.py`. Notice how `_is_valid()` increments `stats["collision_checks"]` (exposed as `planner.collision_checks` on `ScratchPlanner` and returned in `stats` by `rrt`/`rrt_connect`/`rrt_star`/`prm`). Add a second counter for `sample_uniform` calls (or failed vs. passing edge checks). Run two planning problems — one easy (open space) and one hard (the obstacle scene in `demos/00_start_here.py`). How do the counts differ? What does this tell you about where planning time is spent?

4. **Step size and edge resolution sensitivity.** RRT's `step_size` controls how far the tree extends toward each random sample, while `edge_step` (passed to `JointStateSpace.discretize()`) controls how densely each edge is collision-checked. In `planners/scratch.py` (`ScratchPlanner` / `rrt`) and `planners/ompl.py` (`OMPLPlanner(..., step_size=...)`), double and halve `step_size`, then compare waypoint count, path length, and planning time. Then try a coarse `edge_step=1.0` in a cluttered scene: what happens geometrically when `edge_step` exceeds obstacle thickness?

---

**Previous:** [04 Collision Checking](04_collision_checking.md) · **Next:** [06 Path Smoothing](06_path_smoothing.md)
