# Time-Optimal Path Parameterization (TOPP-RA)

> Once the path is fixed, timing is a **one-dimensional optimization problem**.

## At a glance

- You will **explain** how TOPP-RA turns joint limits into bounds on the path speed ṡ, and why it needs a backward pass.
- You will **predict** whether a motion is velocity-limited or acceleration-limited, and what a corner costs.
- You will **compute** the top speed around a bend from the curvature term q''(s)·ṡ², and check it against TOPP-RA.
- **Time:** ~30 min reading + ~20 min notebook. **Prerequisites:** [07 Path vs Trajectory](07_path_vs_trajectory.md).

This document provides a math-level walkthrough of **TOPP-RA (Time-Optimal Path Parameterization via Reachability Analysis)** and explains why it fits so naturally into the modern motion-planning stack.

---

## 1. Problem Statement (Precisely)

Given:

* A geometric path :
    ```math
    (q(s),; s \in [0,1])
    ```
* Joint velocity limits:
    ```math
    (|\dot{q}*i| \le \dot{q}*{i,max})
    ```
* Joint acceleration limits:
    ```math
    (|\ddot{q}*i| \le \ddot{q}*{i,max})
    ```

Find:

> The **fastest possible** timing law (s(t)) such that all constraints are respected.

The geometry is fixed.
Only **time** is optimized.

---

## 2. Path Derivatives Revisited

Recall:

```math
\dot{q} = q'(s) \dot{s}
]
```

```math
[
\ddot{q} = q''(s) \dot{s}^2 + q'(s) \ddot{s}
]
```

Joint limits translate into constraints on:

```math
(\dot{s}) and (\ddot{s}).
```

This is the key reduction:

> A high-dimensional robot becomes a **1D system** along the path.

---

## 3. Velocity Constraints → Upper Envelope

From velocity limits:

```math
[
|q'*i(s)| \dot{s} \le \dot{q}*{i,max}
]
```

This yields:

```math
[
\dot{s} \le \dot{s}_{max}(s)
]
```

This defines a **velocity limit curve** along the path.

No timing may exceed it.

---

## 4. Acceleration Constraints → Feasible Regions

Acceleration limits impose:

```math
[
\ddot{s}*{min}(s, \dot{s}) \le \ddot{s} \le \ddot{s}*{max}(s, \dot{s})
]
```

These bounds depend on:

* Path curvature
* Current speed

This makes naive forward integration unsafe.

---

## 5. Why Greedy Integration Fails

A tempting idea:

* Go as fast as possible
* Brake when needed

This fails because:

* Future curvature matters
* Local decisions can cause dead ends

TOPP-RA solves this globally.

---

## 6. Reachability Analysis (Core Idea)

TOPP-RA asks:

> From this state `((s, \dot{s}))`, can I still reach the goal *without violating constraints*?

It computes:

* Forward reachable sets
* Backward reachable sets

And intersects them.

This guarantees feasibility.

---

## 7. Discretization Along the Path

The path is discretized into stages:

```math
[
s_0, s_1, ..., s_N
]
```

At each stage, TOPP-RA computes:

* Admissible velocity intervals

This turns the problem into a **sequence of convex constraints**.

---

## 8. Why This Becomes Linear Programming

Acceleration constraints can be written as:

```math
[
A_k \ddot{s}_k \le b_k
]
```

This yields:

* Small LPs at each stage
* Solved efficiently

This is where **Seidel’s LP solver** fits.

---

## 9. Algorithm Outline (High Level)

1. Discretize path
2. Compute velocity limits
3. Forward pass (reachability)
4. Backward pass (braking feasibility)
5. Integrate (s(t))

Result:

* Time-optimal
* Constraint-satisfying trajectory

---

## 10. What TOPP-RA Guarantees

TOPP-RA produces:

* Globally time-optimal timing
* Guaranteed constraint satisfaction

It does **not**:

* Change the path
* Handle dynamic obstacles
* Run cheaply online

---

## 11. Why TOPP-RA Is Mostly Offline

TOPP-RA:

* Requires full path knowledge
* Uses global reasoning
* Is relatively heavy

Thus it is best suited for:

* Offline planning
* Precomputed trajectories

---

## 12. In This Repo: One Curve, or a Stop at Every Waypoint

A planner hands you waypoints, not a curve. `ToppraTimeParameterizer` can time them in two ways (`mode=`):

* **`"smooth"` (the default).** The waypoints are treated as samples of **one** curve, a cubic spline `q(s)`, and TOPP-RA times the whole thing in a single solve. The robot keeps moving through the waypoints. It slows down only where the path bends, because the `q''(s)·ṡ²` term in section 2 grows with curvature. The spline must not wander away from the path the collision checker approved, so wherever it strays more than `max_deviation` (0.01 rad) from the straight line between two waypoints, an extra waypoint is added there and the spline is refitted. A smooth input passes unchanged. A sharp corner becomes a tight curve that the robot takes slowly.
* **`"stop_at_waypoints"` (explicit fallback).** Every straight segment is timed on its own, from rest to rest. The robot follows the polyline *exactly*, which is why it is the safe choice when corners must not be cut by even a milliradian. It is also slow: every waypoint costs a full deceleration and acceleration.

Here is the same geometry timed both ways:

```python
import numpy as np
from parameterization import ToppraTimeParameterizer

# 40 waypoints on a quarter circle: a dense, smooth path like the ones smooth_path returns
s = np.linspace(0, np.pi / 2, 40)
arc = np.column_stack([np.cos(s), np.sin(s)])

for mode in ["stop_at_waypoints", "smooth"]:
    t, q = ToppraTimeParameterizer(v_max=np.ones(2), a_max=np.ones(2), mode=mode).compute(arc)
    print(f"{mode:18s} {t[-1]:5.2f} s")
```

```text
stop_at_waypoints  14.83 s
smooth              2.55 s
```

The geometry is the same, but the timing is almost 6× faster. Forty stops are pure waste when the waypoints only *sample* a curve. This is why the default pipeline is **shortcut → `smooth_path` (a curve checked against collisions and joint limits) → TOPP-RA in `"smooth"` mode**. See [Path Smoothing](06_path_smoothing.md).

(`tests/test_parameterization.py` runs this snippet and checks the printed numbers, so they stay true.)

One honest caveat, straight from section 7: TOPP-RA enforces the limits **at its gridpoints**, every `GRID_STEP = 0.005` rad of path here. Between gridpoints, on a tight curve, the acceleration can overshoot a little: about 6 % at a sharp corner. If a limit is truly hard, pass a slightly lower `a_max` (e.g. 95 %) or a finer grid. The third "Break it" experiment below makes the effect visible.

![Left: the phase plane, path speed ṡ against arc length s for one 3-waypoint path. The smooth timing (1.95 s) and the stop-at-waypoints timing (2.00 s) both rise and fall along the acceleration limits; at the middle waypoint the stop version drops to zero while the smooth one dips only to about 0.3 rad/s. Right: the three joint velocities of the smooth timing over 1.95 s, all inside the ±2 rad/s limit lines.](figures/08_toppra_phase_profile.png)
*What to notice: the whole timing problem lives in this 2D (s, ṡ) plane. Each limit becomes a ceiling on ṡ, and the corner is where the ceiling dips. Here it is acceleration, not velocity, that binds.*

---

## 13. Takeaway

> TOPP-RA is optimal because it looks **ahead**.

It treats time parameterization as a global feasibility problem, not a local control problem.

---

## 14. What Comes Next

TOPP-RA is mathematically elegant.

But industry often prefers something else.

Why?

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/08_timing_comparison.ipynb)

```bash
python demos/09_toppra_vs_ruckig.py   # one path timed three ways: TOPP-RA smooth, TOPP-RA with a stop, Ruckig
python demos/07_plan_and_time.py      # TOPP-RA on a real planned-and-smoothed UR5 path
```

Demo 09 prints:

```text
                          duration  peak |acc|  peak |jerk|
TOPP-RA, smooth             1.20 s      2.00        288.9
TOPP-RA, stop at q_mid      1.67 s      2.00        449.3
Ruckig                      2.61 s      1.69          5.3
```

> [!TIP]
> **Break it.** Find out which limit is really in charge.
>
> 1. **Change:** make acceleration nearly free. **Predict:** how long can the move possibly take if only `v_max = 1 rad/s` binds? (The largest single-joint travel on this path is 0.7 rad.) **Then run:** `python demos/09_toppra_vs_ruckig.py --a-max 1000` **You should see:** both TOPP-RA rows drop to `0.71 s`: purely velocity-limited, and stopping at `q_mid` now costs nothing. Ruckig stays at `2.61 s`, because its jerk limit is now what binds.
> 2. **Change:** let the smooth mode cut a sharp 90° corner wider, using `max_deviation`. **Predict:** does a looser tolerance buy much, and what happens if it's very tight? **Then run:**
>    ```bash
>    python -c "import numpy as np; from parameterization import ToppraTimeParameterizer as T; c = np.array([[0., 0.], [1., 0.], [1., 1.]]); print([round(float(T(np.ones(2), np.ones(2), max_deviation=d).compute(c)[0][-1]), 2) for d in (0.001, 0.01, 0.1, 0.3)])"
>    ```
>    **You should see:** `[4.01, 3.85, 3.53, 3.26]`. A wider corner is faster, but every extra radian of deviation is geometry nobody collision-checked. At `0.001` it is no faster than a full stop (`mode="stop_at_waypoints"` gives `4.00 s`): a corner that sharp has to be taken nearly at rest either way.
> 3. **Change:** give TOPP-RA a coarse grid, one gridpoint every 0.1 rad instead of 0.005. **Predict:** will the limits still hold between the gridpoints? **Then run:**
>    ```bash
>    python -c "import numpy as np, parameterization.toppra_parameterization as tp; tp.GRID_STEP = 0.1; p = np.array([[0, -1.57, 1.57, -1.57, -1.57, 0], [0.8, -1.2, 1.2, -1.0, -1.2, 0.5], [1.57, -1.57, 1.57, -1.57, -1.57, 0]]); t, q = tp.ToppraTimeParameterizer(np.full(6, 2.0), np.full(6, 3.0), n_samples=4000).compute(p); a = np.gradient(np.gradient(q, t, axis=0), t, axis=0); print(f'{t[-1]:.2f} s, peak |acc| {np.abs(a).max():.2f} (limit 3)')"
>    ```
>    **You should see:** `2.00 s, peak |acc| 7.06 (limit 3)`: more than twice the limit, and a "faster" trajectory that is really just illegal. Put `tp.GRID_STEP = 0.005` (the default) back and you get `2.05 s, peak |acc| 3.18`; with `0.001`, `3.03`. Constraints that are only checked at samples hold only at samples, and the same lesson as collision checking (chapter 04) applies here.

## Check yourself

```bash
python -m exercises check 08      # slowest_speed_on_circle(): curvature caps speed, checked against TOPP-RA
python -m exercises challenge     # "fastest-trajectory": beat par within the limits
```

## Exercises

1. **Velocity profile inspection.** Run `demos/09_toppra_vs_ruckig.py` and examine the joint velocity profile for TOPP-RA. Does it always saturate the velocity limit? Find a segment where it does not reach `v_max` and explain geometrically why — what property of the path at that location prevents the robot from moving faster?

2. **What `n_samples` controls.** In `parameterization/toppra_parameterization.py`, the `ToppraTimeParameterizer` takes an `n_samples` parameter. The docstring explains what it does. Verify this experimentally: run the same path with `n_samples=10` and `n_samples=1000`. Does the trajectory duration change? Does the motion of the robot change? What does change, and why does it matter for a real controller running at a fixed rate?

3. **Number of TOPP-RA stages.** TOPP-RA discretizes the path into stages (section 7). What determines how many stages are used? Find `GRID_STEP` in `parameterization/toppra_parameterization.py` and see how `_compute_smooth()` turns it into gridpoints. If you double the number of stages on a fixed path, what happens to: (a) solver runtime, (b) constraint satisfaction accuracy, (c) the computed trajectory duration?

4. **Forward pass failure.** Section 5 explains why greedy forward integration fails. Construct a 2D example (on paper) with a path that has a tight curve near the end. Draw the velocity limit curve and show a forward-greedy trajectory that violates the braking constraint. Then show how the backward pass from the TOPP-RA algorithm would have caught this before it happened.

---

**Previous:** [07 Path vs trajectory](07_path_vs_trajectory.md) · **Next:** [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md)
