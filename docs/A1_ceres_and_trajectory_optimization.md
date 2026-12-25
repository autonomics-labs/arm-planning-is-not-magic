# Trajectory Optimization: CHOMP on the UR5 (and Where Ceres Fits)

> Sampling planners *search* for a path. Trajectory optimizers *bend* one, downhill on a cost you can read.
> They find better paths when they work, and they don't always work.

## At a glance

- **Explain** what CHOMP minimizes (smoothness plus a price on clearance), and how chapter 02's Jacobian turns
  that price into a push on every joint.
- **Run** CHOMP on demo 00's scene, and compare it with the course's RRT-Connect → `smooth_path` → TOPP-RA:
  path length, clearance and execution time.
- **Measure** why optimizers are *local*: how often CHOMP fails on random problems that sampling solves, and what
  "sample, then optimize" buys.
- **Decide** when to use which, and where a least-squares library like Ceres fits.
- **Time:** ~30 min reading + ~20 min experiments. **Prerequisites:** [02 Forward Kinematics](02_forward_kinematics.md)
  (the Jacobian), [05 Sampling-Based Planning](05_sampling_based_planning.md), [06 Path Smoothing](06_path_smoothing.md),
  [08 TOPP-RA](08_toppra.md). This appendix is optional: the main path ends with chapter 12.

---

## 1. Search or optimize?

Chapters 05–06 plan by **search**: try configurations until a chain of free ones joins the start to the goal, then
polish it. A **trajectory optimizer** starts from a guess, often just the straight line through the obstacles, and
moves *every waypoint at once* to lower a cost:

```
sampling:      RRT-Connect (search)     → smooth_path (polish)          → TOPP-RA (timing)
optimization:  straight line (a guess)  → CHOMP (bend the whole path)   → TOPP-RA (timing)
```

**CHOMP** (Covariant Hamiltonian Optimization for Motion Planning; Ratliff, Zucker, Bagnell and Srinivasa, 2009) is
the classic teaching example, because the whole algorithm is one update rule. MoveIt ships it as a planner, next
to STOMP. The course's version is [`planners/chomp.py`](../planners/chomp.py),
about 350 lines of commented NumPy, on the UR5 with the same capsules, obstacles and checker as every other chapter.

CHOMP optimizes the **path**, not its timing: both rows end with TOPP-RA.

---

## 2. The cost

The path is $`N`$ free waypoints $`\xi = (q_1, \dots, q_N)`$ between the fixed start $`q_0`$ and goal $`q_{N+1}`$
(40 waypoints in all). CHOMP minimizes

```math
U(\xi) = \underbrace{\tfrac{1}{2} \sum_{k=0}^{N} \big\| (N+1)(q_{k+1} - q_k) \big\|^2}_{\text{smoothness}}
\;+\; \lambda \underbrace{\sum_{k=1}^{N} \sum_{p} c\big(d_p(q_k)\big)}_{\text{obstacles}}
```

- **Smoothness** is the sum of squared steps. It pulls the path short and even, and it's a fixed quadratic: its
  gradient is one matrix product.
- **Obstacles** puts a price on the **clearance** $`d_p`$ of points along the arm: every 3 cm along each of the
  UR5's 14 collision capsules (the 8 along the chain and the 6 joint housings, chapter 04), 77 points in all.
  $`d_p`$ is the signed distance from the point to the nearest obstacle or the floor (negative inside), minus its
  capsule's radius. The price is CHOMP's hinge, with a margin $`\varepsilon`$ = 5 cm:

```math
c(d) = \begin{cases} 0 & d \ge \varepsilon \quad \text{(far enough: free)}
\\ \dfrac{(d - \varepsilon)^2}{2\varepsilon} & 0 \le d < \varepsilon \quad \text{(inside the margin: a gentle push)}
\\ \dfrac{\varepsilon}{2} - d & d < 0 \quad \text{(in collision: a steady push out)} \end{cases}
```

- **Self-collision** is priced the same way: every capsule pair that the checker tests pays for the distance between
  the closest points of the two axes, minus both radii. Its margin is 2 cm, because some pairs sit close by design:
  in demo 00's start pose, a joint housing is 1 mm from a capsule two links away.

The weight $`\lambda`$ (10 here) says how much clearance is worth against length.

**This is a simplified CHOMP.** The paper's obstacle term weights each point's cost by how fast that point moves
through the room (an integral over its workspace arc length), so that rushing through a costly region isn't cheaper.
That weighting adds two terms to the gradient: a projection that keeps only the push across the point's motion, and a
curvature term (Ratliff et al. 2009, Eq. 4). Summing the cost at each waypoint, as here, keeps the gradient to chapter
02's Jacobian (section 3), and the result is still checked at a fine resolution (section 4).

---

## 3. The gradient is chapter 02's Jacobian

To move a point $`p`$ out of an obstacle, CHOMP needs to know which way each joint moves it. That's the linear part
of the geometric Jacobian from [chapter 02](02_forward_kinematics.md): turning joint $`j`$ (axis $`z_j`$ through
$`o_j`$) moves $`p`$ at $`z_j \times (p - o_j)`$ per rad/s. The chain rule gives

```math
\frac{\partial\, c(d_p)}{\partial q_j} = c'(d_p)\; \nabla d(p) \cdot \big(z_j \times (p - o_j)\big)
```

where $`\nabla d`$ is the unit vector pointing away from the nearest surface. In `ObstacleCost.gradient`, for all
waypoints and points at once:

```python
velocity = np.cross(axes[:, None, :, :], points[:, :, None, :] - origins[:, None, :, :])   # z_j x (p - o_j)
gradient = np.einsum("wp,wpc,wpjc->wj", slope, grad_d, velocity * body.moved_by[None, :, :, None])
```

`moved_by` is the bookkeeping: joint $`j`$ only moves the links after it. For self-collision, the two closest points
move with their own links, and the distance changes at $`u \cdot (v_a - v_b)`$, where $`u`$ points from one to the other.
The tests check this gradient against finite differences on random configurations.

---

## 4. The covariant step, and why the result is checked

A plain gradient step pushes only the waypoints that touch an obstacle: one waypoint jumps out of line, the path
gets a spike, and smoothness drags it back next iteration. CHOMP's step is **covariant**: the gradient is multiplied
by $`A^{-1}`$, the inverse of the smoothness matrix ($`A = K^\top K`$, $`K`$ the finite differences):

```math
\xi \leftarrow \xi - \eta\, A^{-1} \big(\nabla F_\text{smooth} + \lambda \nabla F_\text{obs}\big)
```

$`A^{-1}`$ spreads one waypoint's push over its neighbours as a smooth bump, so the whole path bends. Two more
practical pieces:

- **A trust region:** if any joint of any waypoint would move more than 0.05 rad in one iteration, the whole step
  is scaled down. A big first step can fling the path to a different way around the obstacles (Break it 3).
- **The final check:** the cost only sees 40 waypoints, and the segments between them can cut corners, the same
  trap as edge checking in [chapter 04](04_collision_checking.md). `chomp()` reports `collision_free` only after the
  course's own checker has passed every 0.01 rad of the result, obstacles, floor and self. A path that fails is
  returned too, and labelled as such. `ChompPlanner.plan()` returns `None` for it, like the sampling planners.

---

## 5. Run it

Save this as `try_chomp.py` in the repo root and run `python try_chomp.py`:

```python
ITERATIONS, WAYPOINTS, MAX_MOVE, OBSTACLE_WEIGHT = 600, 40, 0.05, 10.0   # Break it: change ONE of these

import importlib
from core.robot_model import UR5RobotModel
from planners import compute_path_length
from planners.chomp import ObstacleCost, chomp

demo00 = importlib.import_module("demos.00_start_here")
robot = UR5RobotModel()
checker = demo00.SCENE.apply_collision(robot)                 # demo 00's obstacles, floor and self-collision
result = chomp(checker, demo00.Q_START, demo00.Q_GOAL, iterations=ITERATIONS, waypoints=WAYPOINTS,
               max_move=MAX_MOVE, obstacle_weight=OBSTACLE_WEIGHT)

worst = min(ObstacleCost(checker).clearances(q).min() for q in result.path)
print(f"{result.seconds:.1f} s, path {compute_path_length(list(result.path)):.2f} rad, "
      f"cost {result.cost_history[0]:.1f} -> {result.cost_history[-1]:.2f}")
print(f"closest waypoint clearance: {worst * 100:+.1f} cm")
print("collision-free every 0.01 rad:", result.collision_free)
```

```text
1.8 s, path 2.36 rad, cost 36.5 -> 0.71
closest waypoint clearance: +0.5 cm
collision-free every 0.01 rad: True
```

The straight line is 1.57 rad long and 9 cm deep in the slab. CHOMP bends it out to a 2.36 rad path. Its cost
never reaches zero: the start pose itself is only 0.55 cm above the slab, and the ends can't move.

Then compare it with the course's pipeline, on the same scene, all timed by TOPP-RA (demo 00's limits):

```bash
python demos/A1_chomp_ur5.py
```

```text
method                                 compute       length   clearance     colliding    TOPP-RA
straight line (no planning)             0.00 s     1.57 rad     -9.2 cm   136 / 159       2.05 s
RRT-Connect + smooth_path (course)      0.44 s     9.51 rad     +5.3 cm     0 / 993       7.12 s
CHOMP from the straight line            1.80 s     2.36 rad     +4.9 cm     0 / 257       3.32 s
RRT-Connect + smooth_path + CHOMP       2.24 s     7.70 rad     +4.5 cm     0 / 790       6.70 s

clearance: the closest any capsule comes to an obstacle (negative: inside), over the middle 80 % of the
  path: the start pose itself is only 0.55 cm above the slab, and every path starts there;
colliding: samples, every 0.01 rad, where the course's checker (obstacles, floor, self) reports a hit.
```

![Clearance along each path, and CHOMP's cost per iteration](figures/A1_chomp_ur5.png)

*What to notice: on the left, CHOMP's path (red) stays near its 5 cm margin and is four times shorter than the
sampled detour (blue), so TOPP-RA executes it in less than half the time. Started from that sampled path instead
(green), CHOMP shortens it from 9.51 to 7.70 rad in its 600 iterations: it improves steadily from where it starts.
On the right, almost all of the work happens in the first 20 iterations.*

> [!TIP]
> **Break it.** Change one value in the first line of `try_chomp.py`, predict, then run.
>
> 1. **Forget the obstacles:** `OBSTACLE_WEIGHT = 0.0`. **You should see** a 1.57 rad path, the closest waypoint
>    at `-9.1 cm`, and `False`: with nothing but smoothness, the straight line is already optimal.
> 2. **Use too few waypoints:** `WAYPOINTS = 8`. **You should see** every waypoint clear (`+0.5 cm`, the start pose)
>    and still `False`. The segments between the waypoints cut through the slab, and only the final check notices:
>    the optimizer's cost is 0.11, lower than with 40 waypoints.
> 3. **Remove the trust region:** `MAX_MOVE = 1e9`. **You should see** `True`, but a 3.65 rad path instead of 2.36.
>    The first full-size steps throw the path to a different way around the obstacles, and CHOMP never comes back:
>    it only ever goes downhill from where it is.
> 4. **Start from a different guess:** in the demo's table, CHOMP started from the sampled path ends 7.70 rad long,
>    three times longer than from the straight line, at the same cost (0.71). It is not stuck: it is slow. Run
>    `python demos/A1_chomp_ur5.py --budget`: with 3,000 iterations the path is 3.98 rad, with 10,000 it is 2.30 rad,
>    the straight-line answer. The 600-iteration budget stopped CHOMP on the way.

---

## 6. How often does it work?

Demo 00 is one problem. To measure reliability, `--sweep` draws random problems and runs all three methods on each:

```bash
python demos/A1_chomp_ur5.py --sweep 12      # about 5 minutes
```

Each problem is a free random start and goal whose straight line collides. One detail matters for honesty: about
4 in 10 free random UR5 configurations sit in pockets of this scene that nothing can leave, the arm low and folded
under the slab. A problem with such an end has no solution, and counting it would only measure luck. So the sweep
keeps a problem only if both ends can be reached from demo 00's start, which guarantees that a path exists.

```text
CHOMP from the straight line       11 / 12 solved, median  1.89 s
RRT-Connect + smooth_path          12 / 12 solved, median  0.05 s
RRT-Connect + smooth_path + CHOMP  12 / 12 solved, median  2.06 s
CHOMP from the straight line: shorter than RRT-Connect + smooth_path in 11 of 11 (median 6.13 vs 7.25 rad)
... + CHOMP: shorter than RRT-Connect + smooth_path in 11 of 12 (median 7.32 vs 7.85 rad)
```

| 12 solvable problems | Solved | Median planning time | Median length, vs RRT-Connect + `smooth_path` |
|---|---:|---:|---|
| CHOMP from the straight line | **11 / 12** | 1.9 s | **6.13 vs 7.25 rad**, shorter in all 11 it solved |
| RRT-Connect + `smooth_path` | **12 / 12** | **0.05 s** | – |
| RRT-Connect + `smooth_path`, then CHOMP | **12 / 12** | 2.1 s | 7.32 vs 7.85 rad, shorter in 11 |

The one failure (problem 6) is a self-collision: two of the arm's own capsules touch somewhere along CHOMP's path, and
only the final check caught it. On 40 problems drawn the same way the picture holds:

- **CHOMP from the straight line** solves 34. The 6 failures are 5 self-collisions and 1 box.
- **Sampling** solves 39. Its one failure ran out of RRT-Connect's default 5,000 iterations.
- **Sample, then optimize** also solves 39.
- **When both solve:** CHOMP's path is shorter in 33 of 34 (median 5.85 vs 8.34 rad), and TOPP-RA executes it
  faster in 30 (median 4.02 vs 5.48 s).

That is this appendix's lesson in numbers. **Optimization finds better paths; sampling finds paths.** CHOMP is
local: started in the wrong valley, it stays there, and only a check after the fact tells you. Sampling keeps trying.
Doing both, sample then optimize, is as reliable as sampling and shorter than smoothing alone, though with a
600-iteration budget it stays longer than a CHOMP from the straight line (Break it 4).

> [!NOTE]
> **Why "solvable" problems.** Drawn uniformly, most random pairs on this scene have no solution at all: OMPL's
> RRT-Connect, given 30 s each, solved 2 of 12 such pairs, and CHOMP solved none. A sweep like that measures the
> scene, not the planners. The `solvable_pairs` filter costs most of the sweep's run time.

---

## 7. When to use which

| Situation | Use | Why |
|---|---|---|
| You need *a* path, in a cluttered or unfamiliar scene | **Sampling** (RRT-Connect + `smooth_path`) | It keeps trying until it finds one; CHOMP stops in the first valley it reaches |
| Open scene, and path quality matters (short, smooth, clear) | **CHOMP from the straight line**, with sampling as the fallback when its check fails | Shorter paths and faster execution, when it works |
| You need a path every time, and want it as good as you can get | **Sample, then optimize**: RRT-Connect + `smooth_path`, then CHOMP from that path (MoveIt can run CHOMP after another planner) | As reliable as sampling, shorter than smoothing alone; with the same budget it stays longer than from the straight line |
| Timing, dynamics or constraints as variables too | **Direct collocation / SQP** (TrajOpt, Drake) | Beyond this appendix: see Kelly 2017 |
| A least-squares fit with no collisions: splines, calibration, refining a fixed path | **Ceres** (or SciPy's `least_squares`) | Section 8 |

Whatever you use, two rules from the main course still hold: **check the result with the real collision checker at a
fine resolution** (an optimizer's cost is not a proof), and **time it with TOPP-RA or Ruckig** (CHOMP's waypoints say
where to go, not when).

---

## 8. Where Ceres fits

[Ceres Solver](http://ceres-solver.org) is a C++ library for **nonlinear least squares**:

```math
\min_x \sum_i \| r_i(x) \|^2
```

You write the residuals $`r_i`$ (the things you dislike: bending, distance from a reference, overshooting a limit),
and it finds the $`x`$ that makes their squares smallest. It can clamp variables to boxes and down-weight outliers,
but it has no general constraints: a velocity limit or a clearance must become a residual, a **penalty**, which can
be outweighed. It knows nothing about collisions. So Ceres is a **refinement** tool: it polishes a path that a planner
found; it doesn't discover one.

| Tool | Solves | Guarantees |
|---|---|---|
| RRT-Connect (OMPL, chapter 05) | Geometry: *a* collision-free path | Probabilistic completeness |
| CHOMP (this appendix) | Geometry: a short, clear path near its start | Local optimality, *then* the checker's verdict |
| TOPP-RA (chapter 08) | Timing along a fixed path | Time optimality on the grid |
| Ruckig (chapter 09) | Online point-to-point timing | Time optimality with jerk limits |
| Ceres | Least-squares refinement | Local optimality |

The same idea fits in 20 lines of Python with SciPy's `least_squares`. Save this as `try_optimization.py` and run it.
It smooths a planner's 2-D path that bows over a disk:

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

The optimizer flattens the planner's bow (from 0.30 m high to about 0.17 m) and stops 2 cm from the disk, the margin
the obstacle residual asks for. Make the penalty soft (`W_OBSTACLE = 0.1`) and the path ends `-0.003 m` *inside* the
disk: a penalty is a price, not a wall. Use `N_WAYPOINTS = 4` and the waypoints are clear while the path between them
is at `-0.016 m`: CHOMP's Break it 2, in 2-D.

## Check yourself

```bash
python -m exercises check A1      # write CHOMP's obstacle_cost() and its slope; the check then plans demo 00 with it
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Every one of CHOMP's waypoints is collision-free. Is its path?</strong></summary>

**Not necessarily.** The cost only sees the waypoints, and the straight segments between them can cut through an
obstacle (Break it 2: all 8 waypoints clear, the path still collides). That's why `chomp()` runs the course's checker
every 0.01 rad before it calls a path collision-free.

</details>

<details>
<summary><strong>Why does CHOMP, started from the sampled path, end three times longer than CHOMP from the straight line?</strong></summary>

**Because 600 iterations is not enough from there.** CHOMP only ever goes downhill from its starting guess, and the
sampled path is far from the answer, so it needs many more steps: 3.98 rad after 3,000 and 2.30 rad after 10,000
(`--budget`), at the same cost. On this scene the seed's way round is not a trap, only a long walk. Real traps exist (exercise 4's
three waypoints, with the middle one barred from (−0.2, 0.2), have two), but this is not one.

</details>

<details>
<summary><strong>CHOMP solved demo 00 in 2 s with a path four times shorter. Why doesn't the course plan with it?</strong></summary>

**Because a planner must find a path whenever one exists, and CHOMP doesn't** (section 6). Sampling is slower to make
pretty and gives longer paths, but it keeps trying. The best of both is often to sample first, then optimize.

</details>

## Exercises

1. **A fallback planner.** Write `plan(start, goal)` that runs CHOMP from the straight line and, if its check fails,
   RRT-Connect + `smooth_path`. Run it on the sweep's problems (`solvable_pairs` in `demos/A1_chomp_ur5.py`). How
   often is each half used, and what does the fallback cost in median planning time?

2. **Residual design tradeoffs.** Section 8's smoothness residual `q_{k+1} - 2q_k + q_{k-1}` penalizes acceleration.
   Write a residual that penalizes jerk instead, using neighbouring waypoints. How many consecutive waypoints does it
   need, and how does that change the sparsity of the Jacobian a solver works with?

3. **Soft vs hard constraints.** Give a concrete scenario where a soft velocity penalty `max(0, |q_dot| - v_max)` lets
   a least-squares solver return a trajectory that violates the limit. How would you detect it afterwards? What would
   you do if penalties aren't enough?

4. **Local vs global optimality.** Take a 1-DOF, 3-waypoint path with start `q_0 = 0`, end `q_2 = 0.1` and smoothness
   cost `(q_2 - 2 q_1 + q_0)^2`. Forbid the middle waypoint from the interval (−0.2, 0.2). Show that passing above
   (`q_1 = 0.2`) and below (`q_1 = −0.2`) are both local minima, and that one has lower cost. What decides which one an
   optimizer returns? Relate your answer to Break it 4.

## Further reading

- N. Ratliff, M. Zucker, J. A. Bagnell and S. Srinivasa, "CHOMP: Gradient optimization techniques for efficient
  motion planning", ICRA 2009.
- M. Zucker et al., "CHOMP: Covariant Hamiltonian optimization for motion planning", IJRR 32(9–10), 2013.
- M. Kalakrishnan, S. Chitta, E. Theodorou, P. Pastor and S. Schaal, "STOMP: Stochastic trajectory optimization for
  motion planning", ICRA 2011.
- J. Schulman et al., "Finding locally optimal, collision-free trajectories with sequential convex optimization",
  RSS 2013; extended in IJRR 2014 (TrajOpt).
- M. Kelly, "An introduction to trajectory optimization: how to do your own direct collocation", SIAM Review 59(4),
  2017.
- K. M. Lynch and F. C. Park, *Modern Robotics*, Cambridge University Press, 2017, chapter 10 (motion planning,
  including nonlinear optimization).
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005, section 5.1.9 (closest points of two segments).
- S. Agarwal, K. Mierle and others, *Ceres Solver*, http://ceres-solver.org.
- J. Nocedal and S. J. Wright, *Numerical Optimization*, Springer, 2nd ed. 2006 (trust regions, Levenberg–Marquardt).

---

**Previous:** [Capstone: pick a cup off a shelf](capstone.md) · **Next:** [A2 Seidel and Linear Programming](A2_seidel_and_linear_programming.md)
