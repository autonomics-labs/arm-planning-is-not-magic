# Seidel Solver and LP-Based Planning

> If sampling-based planners decide *where* to go, LP solvers decide *how fast you are allowed to go*.

This document explains **Seidel’s LP solver**, why it appears inside motion planners, and how linear programming quietly underpins time-parameterization and feasibility checks in robotics.

## At a glance

- **Explain** why TOPP-RA's speed limits turn into hundreds of tiny two-variable linear programs.
- **Describe** why a simple randomized algorithm (Seidel) beats general-purpose solvers on LPs that small.
- **Measure** what the number of LPs buys you: constraints only hold at the gridpoints where an LP was solved.
- **Time:** ~10 min reading + ~10 min experiment. **Prerequisites:** [08 TOPP-RA](08_toppra.md).

---

## 1. Where LP Fits in the Motion Stack

Recall the pipeline:

```
C-space → Collision-free path → Time-parameterized trajectory → Controller
```

Sampling-based planners (RRT, PRM):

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
Ax \le b
```

Key properties:

* Constraints are linear
* Feasible region is convex
* Global optimum is guaranteed

In motion planning, LPs are used for **feasibility**, not optimality.

---

## 3. What Is Seidel’s Algorithm?

Seidel’s algorithm is a **randomized incremental LP solver** with:

* Expected linear time in low dimensions
* Extremely fast performance for small constraint counts

Why it matters:

* Time-parameterization problems produce **many small LPs**
* Deterministic solvers are overkill

> Seidel is fast because robotics LPs are *small but frequent*.

---

## 4. Where Seidel Is Used in Practice

### TOPP-RA

* Each path segment induces linear constraints
* Velocity bounds become LP feasibility problems
* Seidel solves these repeatedly

### Velocity Scaling

* Emergency slowdowns
* Dynamic limit enforcement
* Online feasibility checks

### Convex Subproblems

* Inside nonlinear optimizers
* Used as inner feasibility checks

---

## 5. Why Not Use Ceres or IPOPT?

| Solver | Purpose                 | Cost     |
| ------ | ----------------------- | -------- |
| Seidel | Fast feasibility        | Very low |
| QP     | Optimal control         | Medium   |
| Ceres  | Nonlinear least squares | High     |

LP solvers are chosen when:

* Constraints are linear
* Speed matters more than optimality

---

## 6. Mental Model

Think of LP solvers as:

> *Traffic cops* that limit how fast you can move along a road.

They don’t plan the road.
They just enforce rules.

---

## 7. Takeaway

* Seidel is not a planner
* It is not an optimizer of motion
* It enforces **dynamic feasibility** efficiently

This is why you see it buried deep in trajectory timing code.

---

## 8. What Comes Next

This is the last page of the course. Execution, where these constraints finally meet a real controller, is covered
in [Controllers and Execution](10_controllers_and_execution.md).

## Run it

This repo's `ToppraTimeParameterizer` calls the `toppra` library with `solver_wrapper="seidel"`: one small LP per
gridpoint along the path, a gridpoint every `GRID_STEP = 0.005` rad. Save this as `try_grid.py` in the repo root
and run `python try_grid.py`:

```python
import time

import numpy as np

import parameterization.toppra_parameterization as tp

tp.GRID_STEP = 0.005          # Break it: radians of path between gridpoints = one small LP each

waypoints = [np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0]),
             np.array([0.8, -1.20, 1.20, -1.00, -1.20, 0.5]),
             np.array([1.57, -1.57, 1.57, -1.57, -1.57, 0.0])]
a_max = np.full(6, 3.0)
start = time.perf_counter()
t, q = tp.ToppraTimeParameterizer(np.full(6, 2.0), a_max, n_samples=4000).compute(waypoints)
solve_ms = (time.perf_counter() - start) * 1000
acc = np.gradient(np.gradient(q, t, axis=0), t, axis=0)
print(f"gridpoints (one LP each): {int(np.ceil(sum(np.linalg.norm(b - a) for a, b in zip(waypoints, waypoints[1:])) / tp.GRID_STEP))}")
print(f"duration {t[-1]:.3f} s, solved in {solve_ms:.0f} ms, worst |acceleration| {np.abs(acc).max():.2f} rad/s^2 (limit 3.00)")
```

```text
gridpoints (one LP each): 507
duration 2.049 s, solved in 11 ms, worst |acceleration| 3.18 rad/s^2 (limit 3.00)
```

About 500 LPs in about 10 ms (timings vary by machine): that is "small but frequent". Notice the worst acceleration is
already 6 % over the limit. The LPs enforce the limit only *at* the gridpoints, and between them the trajectory can
overshoot a little.

> [!TIP]
> **Break it.** Change `tp.GRID_STEP` only, predict, then run. (Chapter 08's "Break it" tried one coarse grid;
> here you see the whole trade-off.)
>
> 1. **Ten times coarser:** `tp.GRID_STEP = 0.05` (51 LPs). **Predict:** a slightly rougher but still legal
>    trajectory? **You should see** a worst acceleration of **13.95 rad/s²**, more than 4× the limit, because the
>    limit is only checked at 51 places along the path.
> 2. **Absurdly coarse:** `tp.GRID_STEP = 1.0` (3 LPs). **You should see** a *faster* trajectory (**1.477 s**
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

3. **LP feasibility vs optimality.** Section 2 notes that in motion planning, LPs are used for feasibility rather than optimality. Explain the difference: what does it mean for an LP to be feasible vs optimal? Give an example from TOPP-RA where you only need to know whether a velocity `s_dot` is admissible, not what the best possible `s_dot` is. Why does checking feasibility allow you to use a simpler and faster algorithm than full optimization?

---

**Previous:** [A1 Ceres and Trajectory Optimization](A1_ceres_and_trajectory_optimization.md) · **Next:** [Back to the course map](../README.md#course-map)
