# Seidel Solver and LP-Based Planning

> If sampling-based planners decide *where* to go, LP solvers decide *how fast you are allowed to go*.

## At a glance

- **Explain** why TOPP-RA's speed limits turn into about three tiny two-variable linear programs per gridpoint (well over a thousand for one path).
- **Describe** why a simple randomized algorithm (Seidel) beats general-purpose solvers on LPs that small.
- **Measure** what the number of LPs buys you: constraints only hold at the gridpoints where an LP was solved.
- **Time:** ~10 min reading + ~10 min experiment. **Prerequisites:** [08 TOPP-RA](08_toppra.md).

---

## 1. Where LP Fits in the Motion Stack

Recall the pipeline:

```
C-space → Collision-free path → Time-parameterized trajectory → Controller
```

The geometric sampling planners in this course (RRT, PRM):

* Ignore time
* Ignore dynamics
* Only care about *geometry*

LP solvers appear **after** a geometric path exists.

Their job:

> Enforce velocity, acceleration, and dynamic constraints *along* a fixed path.

---

## 2. What Is a Linear Program (LP)?

An LP has the form:

```math
\text{minimize } c^T x
```

subject to:

```math
A x \le b
```

Key properties:

* Constraints are linear
* Feasible region is convex
* Global optimum is guaranteed

In TOPP-RA, each LP is tiny (two variables) and is solved to optimality: *what is the highest (or lowest) path speed
still controllable here?* and *what is the largest acceleration I may take now?*

---

## 3. What Is Seidel’s Algorithm?

Seidel’s algorithm is a **randomized incremental LP solver** with:

* Expected linear time in low dimensions
* Extremely fast performance for small constraint counts

Why it matters:

* Time-parameterization problems produce **many small LPs**
* General-purpose LP solvers (simplex, interior point) carry setup overhead that dwarfs a 2-variable problem

> Seidel is fast because robotics LPs are *small but frequent*.

---

## 4. Where Seidel Is Used in Practice

### TOPP-RA

* Each gridpoint induces linear constraints on $`(u, x) = (\ddot s, \dot s^2)`$
* Backward pass: two LPs per gridpoint, the highest and lowest controllable $`\dot s^2`$
* Forward pass: one LP per gridpoint, the largest allowed $`\ddot s`$
* Seidel solves each one exactly (Pham & Pham 2018)
* Seidel is not a planner: it never decides where the arm goes, only how fast it may move along a given path.
* Together, the two passes turn those exact answers into a time-optimal timing that respects the limits at every
  gridpoint

<toppra-phase-plane data-preset="appendixA2"><img src="figures/A2_lp_grid.png" alt="Two plots of real toppra on a 2-joint path with an acceleration limit of 2 rad/s squared. Left: the time-optimal path speed on 8 grid intervals, one dot per gridpoint, next to 64 intervals. Right: joint 2's acceleration along the path, within the limit at every dot but reaching 3.92 rad/s squared between the dots with 8 intervals, and 2.23 with 64."></toppra-phase-plane>
*Unlike chapter 08's version of this widget, which hides its 200-interval grid, this one shows the grid: each dot is a gridpoint where TOPP-RA solved its 3 small LPs, and the limits hold only there. What to notice: with 8 intervals (24 LPs) both joints are within a_max at every dot, yet between the dots joint 2 reaches 3.92 rad/s², 96 % over. Slide the grid to 64 intervals (192 LPs): the overshoot falls to 12 % while the duration barely moves (2.14 → 2.19 s). That is the trade `GRID_STEP` sets in the experiment below.*

### Elsewhere

Tiny LPs like these can also appear wherever a speed or a step has to be scaled to respect linear limits (for
example, slowing a commanded motion down to stay within joint limits), and as small subproblems inside larger
optimizers.

---

## 5. Why Not Use Ceres or IPOPT?

| Solver | Purpose                 | Cost     |
| ------ | ----------------------- | -------- |
| Seidel | Exact tiny LPs          | Very low |
| QP     | Optimal control         | Medium   |
| Ceres  | Nonlinear least squares | High     |

LP solvers are chosen when:

* Constraints are linear
* Each problem is tiny, so a specialized exact solver beats a general-purpose one

---

## Run it

This repo's `ToppraTimeParameterizer` calls the `toppra` library with `solver_wrapper="seidel"`: about three small LPs per
gridpoint (two in the backward pass, one in the forward pass), a gridpoint every `GRID_STEP = 0.005` rad. Save this as `try_grid.py` in the repo root
and run `python try_grid.py`:

```python
import time

import numpy as np

import parameterization.toppra_parameterization as tp

tp.GRID_STEP = 0.005          # Break it: radians of path between gridpoints (one stage, about 3 small LPs)

waypoints = [np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0]),
             np.array([0.8, -1.20, 1.20, -1.00, -1.20, 0.5]),
             np.array([1.57, -1.57, 1.57, -1.57, -1.57, 0.0])]
a_max = np.full(6, 3.0)
tp.ToppraTimeParameterizer(np.full(6, 2.0), a_max).compute(waypoints)   # warm-up: the first call pays a one-time setup cost
start = time.perf_counter()
t, q = tp.ToppraTimeParameterizer(np.full(6, 2.0), a_max, n_samples=4000).compute(waypoints)
solve_ms = (time.perf_counter() - start) * 1000
acc = np.gradient(np.gradient(q, t, axis=0), t, axis=0)
print(f"stages: {int(np.ceil(sum(np.linalg.norm(b - a) for a, b in zip(waypoints, waypoints[1:])) / tp.GRID_STEP))} (about 3 LPs each)")
print(f"duration {t[-1]:.3f} s, solved in {solve_ms:.0f} ms, worst |acceleration| {np.abs(acc).max():.2f} rad/s^2 (limit 3.00)")
```

```text
stages: 507 (about 3 LPs each)
duration 2.049 s, solved in 10 ms, worst |acceleration| 3.18 rad/s^2 (limit 3.00)
```

About 1,500 LPs in about 10 ms, and only a few of those milliseconds are the LPs themselves: the rest is fitting
the spline and sampling 4,000 output rows (timings vary by machine). That is "small but frequent". Notice the worst acceleration is
already 6 % over the limit. The LPs enforce the limit only *at* the gridpoints, and between them the trajectory can
overshoot a little.

> [!TIP]
> **Break it.** Change `tp.GRID_STEP` only, predict, then run. (Chapter 08's "Break it" tried one coarse grid;
> here you see the whole trade-off.)
>
> 1. **Ten times coarser:** `tp.GRID_STEP = 0.05` (51 stages, about 150 LPs). **Predict:** a slightly rougher but still legal
>    trajectory? **You should see** a worst acceleration of **13.95 rad/s²**, more than 4× the limit, because the
>    limit is only checked at 51 places along the path.
> 2. **Absurdly coarse:** `tp.GRID_STEP = 1.0` (3 stages, 9 LPs). **You should see** a *faster* trajectory (**1.477 s**
>    instead of 2.049 s) with **312 rad/s²** of acceleration. Skipping constraints always looks like a speed-up.
> 3. **Five times finer:** `tp.GRID_STEP = 0.001`. **You should see** the overshoot shrink to **3.03 rad/s²**
>    while the solve time roughly triples (about 31 ms here). More LPs buy accuracy, linearly. That is why each
>    one must be fast.

## Check yourself

There is no auto-checked exercise for the appendices. Before running each "Break it" variant, write down how many
LPs it solves and whether the limit will hold. Then try Exercise 1 below against the numbers you saw.

## Exercises

1. **LP size in TOPP-RA.** Section 3 states that Seidel is fast because robotics LPs are "small but frequent." For a path discretized into N stages with a 6-DOF robot, how many decision variables and constraints does each per-stage LP have? Write out the LP at a single stage using the acceleration constraint from section 8 of `08_toppra.md`. Confirm that it is indeed small (2 variables or fewer) regardless of robot DOF.

2. **Seidel vs simplex.** Seidel's algorithm has expected O(d! · m) time in d dimensions with m constraints, while the simplex method has worst-case exponential time but good average-case performance. For d=2 (the TOPP-RA case) and m=12 constraints (6 joints × upper/lower acceleration bounds), compute the expected operation count for Seidel. Why is this preferable to a general-purpose LP solver even if the general solver has better asymptotic complexity for large problems?

3. **Three LPs per stage.** Each TOPP-RA stage solves three LPs: two in the backward pass, one in the forward pass. Using $`x = \dot s^2`$ and $`u = \ddot s`$, write their objectives. Which ones decide the controllable set, and which one decides the motion? Why is it safe for the forward pass to be greedy?

## Further reading

- R. Seidel, "Small-dimensional linear programming and convex hulls made easy," *Discrete & Computational Geometry* 6, 1991: the randomized incremental LP algorithm, in a few pages.
- H. Pham and Q.-C. Pham, "A new approach to time-optimal path parameterization based on reachability analysis," *IEEE Transactions on Robotics* 34(3), 2018: TOPP-RA, including the two-variable stage LPs.

---

**Previous:** [A1 Trajectory Optimization (CHOMP)](A1_ceres_and_trajectory_optimization.md) · **Next:** [A3 Nearest Neighbours](A3_nearest_neighbours.md)
