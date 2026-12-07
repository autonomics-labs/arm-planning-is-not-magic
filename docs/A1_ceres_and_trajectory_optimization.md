# Ceres and Trajectory Optimization (Where Nonlinear Optimization Fits)

> If planners find *where* to move, and time-parameterization decides *how fast*,
> then trajectory optimization decides *how smooth, robust, and well-behaved* the motion is.

This document explains **where Ceres Solver fits in the motion-planning stack**, what problems it is good at, and—just as importantly—what problems it should *not* be used for.

## At a glance

- **Explain** trajectory optimization as "write down what you dislike as residuals, then minimize their squares".
- **Design** residuals for smoothness, closeness to a planner's path, and obstacle clearance, and weigh them.
- **See** why obstacle avoidance is the hard part: soft penalties give way, and waypoints can hide collisions.
- **Time:** ~15 min reading + ~10 min experiment. **Prerequisites:** [08 TOPP-RA](08_toppra.md), [10 Controllers and Execution](10_controllers_and_execution.md).

---

## 1. What Ceres Solver Actually Is

Ceres Solver is a:

> **Nonlinear least-squares optimization library**

It solves problems of the form:

```math
\min_x \sum_i | r_i(x) |^2
```

Where:

* (x) are decision variables
* (r_i(x)) are residuals (errors)

Ceres is **not**:

* A planner
* A collision checker
* A controller

---

## 2. Why Ceres Is Attractive in Robotics

Robotics problems often:

* Are nonlinear
* Are over-constrained
* Require smooth tradeoffs

Examples:

* Smooth joint trajectories
* Fitting splines to waypoints
* Enforcing soft constraints

Ceres excels here.

---

## 3. Where Ceres Fits in the Planning Pipeline

Ceres typically appears **after** geometric planning:

```
Collision-free path (OMPL)
   ↓
Initial trajectory (TOPP-RA / Ruckig / interpolation)
   ↓
Ceres optimization
   ↓
Smoothed, refined trajectory
```

It refines motion — it does not discover it.

---

## 4. Path Optimization vs Trajectory Optimization

Important distinction:

* **Path optimization** modifies geometry
* **Trajectory optimization** modifies timing and smoothness

Ceres can do either *if*:

* You provide a feasible initial guess
* You encode constraints carefully

It does **not** guarantee feasibility on its own.

---

## 5. Typical Ceres Decision Variables

Depending on formulation:

* Joint positions at knot points
* Velocities and accelerations
* Spline control points

Example:

```math
x = { q_0, q_1, ..., q_N }
```

Or:

```math
x = { p_0, p_1, ..., p_M }]
```

for spline control points.

---

## 6. Residual Design (The Real Art)

Ceres is only as good as your residuals.

Common residuals:

### Smoothness

```math
r_{smooth} = q_{k+1} - 2q_k + q_{k-1}
```

### Velocity penalties

```math
r_{vel} = \max(0, |\dot{q}| - \dot{q}_{max})
```

### Acceleration penalties

```math
r_{acc} = \max(0, |\ddot{q}| - \ddot{q}_{max})
```

### Goal tracking

```math
r_{goal} = q_N - q_{goal}
```

This turns hard constraints into **soft costs**.

---

## 7. Why Collision Constraints Are Hard in Ceres

Collision avoidance introduces:

* Non-smoothness
* Discontinuities
* Expensive gradients

As a result:

* Collision costs are approximate
* Often handled via signed distance fields

This is fragile compared to discrete collision checking.

> This is why Ceres is rarely used as a primary planner.

---

## 8. Ceres vs TOPP-RA vs Ruckig

| Tool      | Solves        | Guarantees                 |
| --------- | ------------- | -------------------------- |
| OMPL      | Geometry      | Probabilistic completeness |
| TOPP-RA   | Timing        | Time optimality            |
| Ruckig    | Online timing | Constraint satisfaction    |
| **Ceres** | Refinement    | Local optimality           |

Each tool owns a layer.

---

## 9. Common Failure Modes

Using Ceres to:

* ❌ Plan from scratch
* ❌ Enforce hard collision constraints
* ❌ Replace controllers

Symptoms:

* Slow convergence
* Unsafe trajectories
* Non-reproducible behavior

---

## 10. When Ceres Is the Right Tool

Use Ceres when:

* You already have a feasible trajectory
* You want smoother motion
* You want to trade off multiple objectives

Examples:

* Trajectory smoothing
* Time refinement
* Removing jerk spikes

---

## 11. How Ceres Is Used in Practice

Typical pattern:

1. Planner finds a path
2. Time parameterization generates timing
3. Ceres smooths and refines
4. Controller executes

Ceres is a **polishing step**.

---

## 12. Takeaway

> Ceres does not replace planning.
> It replaces hand-tuned heuristics.

It is a powerful *refinement* tool when used in the right place.

---

## 13. What Comes Next

Now that we understand:

* Planning
* Timing
* Smoothing

The next question is:

> How do we enforce constraints and execute trajectories?

## Run it

Ceres is a C++ library, but the idea fits in 20 lines of Python: SciPy's `least_squares` minimizes the same kind
of residual blocks. Save this as `try_optimization.py` in the repo root and run `python try_optimization.py`
(SciPy comes with the course install). It smooths a planner's 2D path that bows over a disk:

```python
import numpy as np
from scipy.optimize import least_squares

W_FIT, W_OBSTACLE, N_WAYPOINTS = 0.01, 10.0, 20      # Break it: change ONE of these

start, goal = np.array([0.0, 0.0]), np.array([1.0, 0.0])
center, radius = np.array([0.5, 0.0]), 0.15            # a disk sitting on the straight line
t = np.linspace(0, 1, N_WAYPOINTS + 2)[1:-1, None]
guess = start + t * (goal - start) + [0, 0.3] * np.sin(np.pi * t)   # a planner's path, bowing over it

def residuals(flat):                                   # Ceres would call these "residual blocks"
    path = np.vstack([start, flat.reshape(-1, 2), goal])
    smooth = path[:-2] - 2 * path[1:-1] + path[2:]                  # bending (2nd differences)
    fit = W_FIT * (path[1:-1] - guess)                               # stay near the planner's path
    gap = np.linalg.norm(path - center, axis=1) - (radius + 0.02)    # ask for 2 cm clearance
    return np.concatenate([smooth.ravel(), fit.ravel(), W_OBSTACLE * np.minimum(gap, 0.0)])

path = np.vstack([start, least_squares(residuals, guess.ravel()).x.reshape(-1, 2), goal])
dense = np.vstack([a + s * (b - a) for a, b in zip(path[:-1], path[1:]) for s in np.linspace(0, 1, 200)])
print(f"clearance at the waypoints: {np.min(np.linalg.norm(path - center, axis=1)) - radius:+.3f} m")
print(f"clearance along the path:   {np.min(np.linalg.norm(dense - center, axis=1)) - radius:+.3f} m")
```

```text
clearance at the waypoints: +0.020 m
clearance along the path:   +0.018 m
```

The optimizer flattens the planner's bow (from 0.30 m high to about 0.17 m) and stops 2 cm from the disk, exactly
the margin the obstacle residual asks for.

> [!TIP]
> **Break it.** Change one value in the first line, predict, then run.
>
> 1. **Forget the obstacle:** `W_OBSTACLE = 0.0`. **Predict:** the path still goes around, because the
>    planner's path did? **You should see** `-0.100 m`: smoothness pulls the path straight through the disk.
>    The optimizer only knows about an obstacle if a residual mentions it.
> 2. **Make the penalty soft:** `W_OBSTACLE = 0.1`. **You should see** `-0.003 m`, a few millimetres *inside*
>    the disk, although the residual asks for 2 cm of clearance. A penalty is a price, not a wall: here smoothness
>    was worth more (Exercise 2 below).
> 3. **Use fewer waypoints:** `N_WAYPOINTS = 4`. **You should see** every waypoint at `+0.020 m`, but the path
>    between them at `-0.016 m`: the straight segments cut through the disk. Residuals only see the points you
>    give them, which is the same trap as edge checking in [chapter 04](04_collision_checking.md).

## Check yourself

There is no auto-checked exercise for the appendices. Instead, predict each "Break it" number before you run it,
and try Exercise 1 below in the script: add a jerk residual and watch the path change.

## Exercises

1. **Residual design tradeoffs.** Section 6 shows a smoothness residual `r_smooth = q_{k+1} - 2q_k + q_{k-1}` (the discrete second derivative). This penalizes acceleration. If you wanted to penalize jerk instead, what would the residual look like? Write it out using neighboring waypoints. What is the minimum number of consecutive waypoints needed to express a jerk residual, and why does this increase the sparsity pattern of the Jacobian?

2. **Soft vs hard constraints.** Section 6 converts hard velocity limits into soft penalty residuals (`r_vel = max(0, |q_dot| - v_max)`). Give a concrete scenario where this soft formulation allows Ceres to return a trajectory that technically violates the velocity limit. How would you detect this after optimization? What is the correct way to handle hard constraints in a Ceres problem if soft penalties are insufficient?

3. **Local vs global optimality.** Section 4 states that Ceres provides only local optimality. Construct a simple 1-DOF, 3-waypoint example (on paper) where two different smooth trajectories both satisfy all constraints and both are locally optimal for a smoothness cost, but one has lower total cost than the other. What determines which one Ceres finds? How does the initial guess affect this?

---

**Previous:** [10 Controllers and Execution](10_controllers_and_execution.md) · **Next:** [A2 Seidel and Linear Programming](A2_seidel_and_linear_programming.md)
