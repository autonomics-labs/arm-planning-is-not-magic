# Time-Optimal Path Parameterization (TOPP-RA)

> Once the path is fixed, timing is a **one-dimensional optimization problem**.

## At a glance

- You will **explain** how TOPP-RA turns joint limits into bounds on the path speed ṡ, and why it needs a backward pass.
- You will **predict** whether a motion is velocity-limited or acceleration-limited, and what a corner costs.
- You will **compute** the top speed around a bend from the curvature term q''(s)·ṡ², and check it against TOPP-RA.
- **Time:** ~30 min reading + ~20 min notebook. **Prerequisites:** [07 Path vs Trajectory](07_path_vs_trajectory.md).

[Watch the 33-second clip](https://autonomics-labs.github.io/arm-planning-videos/#08-toppra): *TOPP-RA: which limit sets the time?*, narrated, with captions.

---

## 1. Problem Statement (Precisely)

Given:

* A geometric path $`q(s)`$, $`s \in [0, L]`$. In this repo $`s`$ is the distance travelled along the path, in radians of
  joint motion, so $`L`$ is the path length.
* Joint velocity limits $`|\dot q_i| \le \dot q_{i,\max}`$.
* Joint acceleration limits $`|\ddot q_i| \le \ddot q_{i,\max}`$.

Find:

> The **fastest** timing law $`s(t)`$ along this path such that all constraints are respected.

The geometry is fixed.
Only **time** is optimized.

---

## 2. Path Derivatives Revisited

Recall:

```math
\dot q = q'(s)\,\dot s
```

```math
\ddot q = q''(s)\,\dot s^2 + q'(s)\,\ddot s
```

Joint limits translate into constraints on the path speed $`\dot s`$ and the path acceleration $`\ddot s`$.

This is the key reduction:

> A high-dimensional robot becomes a **1D system** along the path.

---

## 3. Velocity Constraints → Upper Envelope

From the velocity limits:

```math
|q_i'(s)|\,\dot s \le \dot q_{i,\max}
```

This yields:

```math
\dot s \le \dot s_{\text{max}}(s)
```

This defines a **velocity limit curve** along the path.

No timing may exceed it.

---

## 4. Acceleration Constraints → Feasible Regions

Acceleration limits impose:

```math
\ddot s_{\text{min}}(s, \dot s) \le \ddot s \le \ddot s_{\text{max}}(s, \dot s)
```

These bounds depend on:

* Path curvature (the $`q''(s)\,\dot s^2`$ term)
* Current speed

Above some speed the interval $`[\ddot s_{\text{min}}, \ddot s_{\text{max}}]`$ is empty: the curvature term alone already exceeds
an acceleration limit. That speed, over all $`s`$, is the **maximum velocity curve** (Bobrow et al. 1985; Shin & McKay
1985). On a bend it is lower than the velocity limit curve of section 3, and it is usually the **active limit**: the one the motion actually reaches.

This makes naive forward integration unsafe.

---

## 5. Why Greedy Integration Fails

A tempting idea:

* Go as fast as possible
* Brake when needed

This fails because:

* Future curvature matters
* Local decisions can cause dead ends: by the time you see the bend, it can be too late to brake for it

TOPP-RA avoids this by looking at the whole path once, backwards from the goal, before it moves.

---

## 6. Controllable Sets (Core Idea)

TOPP-RA asks, at every gridpoint and working **backwards from the goal**:

> *From which path speeds can I still stop in time, without violating any limit?*

That range of speeds is the **controllable set** of that gridpoint. Then it drives **forward**, always as fast as
allowed, but never leaving the controllable set of the next gridpoint. Looking ahead (backwards) once is what makes
the greedy forward pass safe (Pham & Pham 2018).

It does not compute forward reachable sets and intersect them: one backward pass and one forward pass are enough.

---

## 7. Discretization Along the Path

The path is discretized into stages $`s_0, s_1, \dots, s_N`$.

At each stage, TOPP-RA computes:

* The interval of admissible path speeds (the controllable set)

The limits are imposed **at these gridpoints only**. Section 12 shows what that means between them.

---

## 8. Why This Becomes Linear Programming

The joint acceleration $`q''(s)\,\dot s^2 + q'(s)\,\ddot s`$ is not linear in $`(\dot s, \ddot s)`$. TOPP-RA's trick is to
change variables: with $`x = \dot s^2`$ and $`u = \ddot s`$, the joint acceleration $`q''(s)\,x + q'(s)\,u`$ is **linear** in
$`(u, x)`$, and so is the step from one gridpoint to the next, $`x_{i+1} = x_i + 2\,\Delta s\,u_i`$. Every stage becomes a
linear program in just two variables:

```math
a_k\,u + b_k\,x \le c_k
```

This yields:

* Small LPs at each stage: two variables, a few constraints per joint
* Solved exactly and fast

This is where **Seidel’s LP solver** fits ([appendix A2](A2_seidel_and_linear_programming.md)).

---

## 9. Algorithm Outline (High Level)

1. Discretize the path into gridpoints $`s_0 \dots s_N`$.
2. At each gridpoint, write the joint limits as linear constraints on $`(u, x)`$.
3. **Backward pass:** starting from the goal (ṡ = 0), compute the controllable set at every gridpoint: the path
   speeds from which the robot can still stop in time. Two LPs per stage (the highest and the lowest such speed).
4. **Forward pass:** from the start, greedily take the largest acceleration that keeps the next state inside the next
   controllable set. One LP per stage.
5. Integrate $`\dot s(s)`$ into $`s(t)`$.

Result:

* Time-optimal, or within O(Δ) of it where a joint turns around (a zero-inertia point), on a fine enough grid
  (section 10)
* Limits respected at every gridpoint

---

## 10. What TOPP-RA Guarantees

On a fine enough grid, and if the path has no **zero-inertia point**, no timing that respects the limits at the same
gridpoints is faster than TOPP-RA's (Pham & Pham 2018, Theorem 2). A zero-inertia point is where a joint turns around
(its q′ⱼ(s) = 0), so its acceleration limit no longer depends on the path acceleration s̈. They are the most common
kind of switch point. Where the path has one, TOPP-RA's duration is within O(Δ) of that optimum, Δ being the grid step
(Theorem 3), so it still converges to the true optimum as the grid gets finer. The limits hold exactly at the
gridpoints. Between them, on tight curves, they can be exceeded slightly (section 12).

It does **not**:

* Change the path
* Handle dynamic obstacles
* Start from an arbitrary state: it can start moving (a non-zero ṡ at the start), but only along this fixed path, and
  it has no say over the current acceleration
* Bound jerk

---

## 11. Where TOPP-RA Fits

TOPP-RA:

* Requires the whole path before it starts
* Uses global reasoning: one backward and one forward pass over every gridpoint
* Takes milliseconds: about 5–20 ms of solver time for this repo's 3-waypoint UR5 path at 507 stages, depending on
  the machine

That is fast enough to re-time a new path many times a second, but not inside a 1 kHz control loop. Ruckig
([chapter 09](09_ruckig_vs_toppra.md)) takes microseconds and needs only the current and target states.

Thus TOPP-RA is best suited for:

* Timing a planned path once it is known
* Precomputed trajectories, and re-timing whenever a new path arrives

---

## 12. In This Repo: One Curve, or a Stop at Every Waypoint

A planner hands you waypoints, not a curve. `ToppraTimeParameterizer` can time them in two ways (`mode=`):

* **`"smooth"` (the default).** The waypoints are treated as samples of **one** curve, a cubic spline `q(s)`, and TOPP-RA times the whole thing in a single solve. The robot keeps moving through the waypoints. It slows down only where the path bends, because the `q''(s)·ṡ²` term in section 2 grows with curvature. The spline must not wander away from the path the collision checker approved, so wherever it strays more than `max_deviation` (0.01 rad) from the straight line between two waypoints, an extra waypoint is added there and the spline is refitted. A smooth input passes unchanged. A sharp corner becomes a tight curve that the robot takes slowly. That deviation, up to 0.01 rad, is **not** collision-checked again: [chapter 07's table](07_path_vs_trajectory.md#where-the-geometry-can-still-change-after-the-collision-check) lists every step that can move the arm off the checked path, and which ones are re-checked.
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

**Use TOPP-RA's own velocities and accelerations.** `compute(path, derivatives=True)` also returns them at every
sample: section 2's `q'(s)·ṡ` and `q''(s)·ṡ² + q'(s)·s̈`, evaluated on the timed curve. Don't rebuild them from the
positions. On the README's first-plan scene, a cubic spline fitted through the 100 timed samples reaches 1.0055 rad/s
and 2.16 rad/s² against limits of 1.0 and 2.0, while TOPP-RA's own values peak at 1.000 rad/s and 2.001 rad/s² (the
gridpoint caveat above). A controller would be sent the first numbers if you exported re-derived velocities;
`parameterization.trajectory_export` writes the exact ones.

<toppra-phase-plane data-preset="chapter08"><img src="figures/08_toppra_phase_profile.png" alt="Left: the phase plane, path speed ṡ against arc length s for one 3-waypoint path. The smooth timing (1.95 s) and the stop-at-waypoints timing (2.00 s) both rise and fall along the acceleration limits; at the middle waypoint the stop version drops to zero while the smooth one dips only to about 0.3 rad/s. Right: the three joint velocities of the smooth timing over 1.95 s, all inside the ±2 rad/s limit lines."></toppra-phase-plane>
*What to notice: the whole timing problem lives in this 2D (s, ṡ) plane. Each limit becomes a ceiling on ṡ, and the corner is where the ceiling dips. Here acceleration, not velocity, is the active limit. The acceleration panel jumps at the start, the end and every switch: that is the time-optimal (bang-bang) profile, unbounded jerk by design, not a bug. What a jerk limit costs is [chapter 09](09_ruckig_vs_toppra.md)'s widget.*

---

## 13. Takeaway

> TOPP-RA is optimal because it looks **ahead**: one backward pass over the whole path before it moves.

It treats time parameterization as a global problem along a fixed path, not a local control problem.

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/08_timing_comparison.ipynb)

*Not in the browser beta: this notebook uses the real toppra's solver internals, which the browser's teaching port doesn't have, so use Colab or a local install.*

Notebook 08 opens the solver on this chapter's path and plots each step of section 9 on the phase plane: the
maximum velocity curve, the backward pass's *can still stop* bound, the greedy forward pass, and what a coarser grid
does between the gridpoints.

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
> **Break it.** Find out which limit really sets the duration.
>
> 1. **Change:** make acceleration nearly free. **Predict:** how long can the move possibly take if only `v_max = 1 rad/s` limits it? (The largest single-joint travel on this path is 0.7 rad.) **Then run:** `python demos/09_toppra_vs_ruckig.py --a-max 1000` **You should see:** both TOPP-RA rows drop to `0.71 s`: purely velocity-limited, and stopping at `q_mid` now costs nothing. Ruckig stays at `2.61 s`: its jerk limit was already its active limit (its peak acceleration never reached `a_max = 2`, even before).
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

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Is TOPP-RA's output globally time-optimal for the continuous path?</strong></summary>

**It is time-optimal on its grid, when the grid is fine enough** (where a joint turns around, within O(Δ) of it; section 10). The limits are enforced exactly at the gridpoints and can be exceeded between them: about 6 % on sharp corners at the default grid (3.18 against a limit of 3). A finer grid gets closer (3.03 at 0.001) at about three times the solve time.

</details>

<details>
<summary><strong>Why does TOPP-RA work backwards from the goal first?</strong></summary>

**So the forward pass never arrives too fast to brake.** The backward pass computes, for each gridpoint, the speeds from which the goal can still be reached. The forward pass then accelerates as hard as it can while staying inside those sets.

</details>

<details>
<summary><strong>Does TOPP-RA limit jerk?</strong></summary>

**No.** Its path acceleration s̈ is piecewise constant and can switch between its bounds instantly, so joint acceleration jumps (from +a_max to −a_max on a straight segment) and jerk is unbounded. That's the gap Ruckig fills (chapter 09).

</details>

<details>
<summary><strong>My trajectory's acceleration jumps at the start and the end. Is that a bug?</strong></summary>

**No: it is what time-optimal means.** The fastest way to leave rest under an acceleration limit is to use the whole limit at once, so TOPP-RA's acceleration steps from 0 to a_max at t = 0 (on the joint whose limit is reached; 3 rad/s² in demo 10), back to 0 at the end, and between the limits at every switch. You see the steps in notebook 08's acceleration plot, the widget's acceleration panel, `demos/07_trajectory_plots.py` and demo 10's feedforward. A finite-difference plot rounds each step over a sample or two; it doesn't remove it.

When the steps matter (a real arm's gearboxes and links ring when the torque jumps), bound jerk: Ruckig's timing starts and ends with zero acceleration and changes it by at most j_max rad/s² per second. It costs time: demo 09 prints 1.20 s for TOPP-RA and 2.61 s for Ruckig on the same waypoints, and demo 09 and notebook 09 plot the two side by side. [Chapter 09](09_ruckig_vs_toppra.md)'s widget lets you change the jerk limit and see how much of that time it costs. `demos/10_tracking_controller.py --jerk-limit 10` shows what it changes for chapter 10's controller.

</details>

<details>
<summary><strong>Does TOPP-RA change the path?</strong></summary>

**No, only the timing along it.** The path q(s) is fixed; TOPP-RA chooses how fast to move along it. (This repo's wrapper rounds corners first in its default mode; see chapter 07.)

</details>

## Exercises

1. **Velocity profile inspection.** Run `demos/09_toppra_vs_ruckig.py` and examine the joint velocity profile for TOPP-RA. Does it always saturate the velocity limit? Find a segment where it does not reach `v_max` and explain geometrically why — what property of the path at that location prevents the robot from moving faster?

2. **What `n_samples` controls.** In `parameterization/toppra_parameterization.py`, the `ToppraTimeParameterizer` takes an `n_samples` parameter. The docstring explains what it does. Verify this experimentally: run the same path with `n_samples=10` and `n_samples=1000`. Does the trajectory duration change? Does the motion of the robot change? What does change, and why does it matter for a real controller running at a fixed rate?

3. **Number of TOPP-RA stages.** TOPP-RA discretizes the path into stages (section 7). What determines how many stages are used? Find `GRID_STEP` in `parameterization/toppra_parameterization.py` and see how `_compute_smooth()` turns it into gridpoints. If you double the number of stages on a fixed path, what happens to: (a) solver runtime, (b) constraint satisfaction accuracy, (c) the computed trajectory duration?

4. **Forward pass failure.** Section 5 explains why greedy forward integration fails. Construct a 2D example (on paper) with a path that has a tight curve near the end. Draw the velocity limit curve and show a forward-greedy trajectory that violates the braking constraint. Then show how the backward pass from the TOPP-RA algorithm would have caught this before it happened.

---

**Previous:** [07 Path vs trajectory](07_path_vs_trajectory.md) · **Next:** [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md)
