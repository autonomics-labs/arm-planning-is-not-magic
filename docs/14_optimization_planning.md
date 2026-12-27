# Optimization-Based Planning Beyond CHOMP: STOMP, TrajOpt and Which Side You End On

> Appendix A1's CHOMP needs a gradient and stays near its start. This chapter tries two other optimizers on the same
> UR5 scene, then measures what "near its start" really means.

## At a glance

- **Explain** how STOMP improves a path with *no gradient* (noise, a cost, a weighted average), and how TrajOpt-lite
  turns clearance into a constraint that a convex solver can respect.
- **Run** CHOMP, STOMP and TrajOpt-lite on demo 00's scene, from the straight line and from a sampled path.
- **Measure** how often each one works, and which side of an obstacle each one ends on, from different starts.
- **Decide** when to use which, and what a production planner does differently.
- **Time:** ~30 min reading + ~20 min experiments. **Prerequisites:**
  [A1 Trajectory Optimization](A1_ceres_and_trajectory_optimization.md) (this chapter reuses its cost and checker),
  [05 Sampling-Based Planning](05_sampling_based_planning.md). This chapter is optional: the main path ends with
  chapter 12.

[Watch the 44-second clip](https://autonomics-labs.github.io/arm-planning-videos/#14-optimization-planning): *The seed picks the side*, narrated, with captions.

---

## 1. Three ways to bend a path

All three start from a path and move its waypoints to lower a cost, then hand the result to the same checker. They
differ in what they ask of the cost:

| Method | Needs | Moves the path by | In the course |
|---|---|---|---|
| **CHOMP** (A1) | the cost's *gradient* | a smooth step downhill | [`planners/chomp.py`](../planners/chomp.py) |
| **STOMP** | only the cost's *value* | the average of lucky noisy copies | [`planners/stomp.py`](../planners/stomp.py) |
| **TrajOpt-lite** | each clearance and its *slope*, as a constraint | a trust-region step of a convex problem | [`planners/trajopt.py`](../planners/trajopt.py) |

All three score a path with the same price on clearance as A1 (a 5 cm margin; `ObstacleCost.cost` and
`ObstacleCost.rows`, added for this chapter), and all three report success only when the course's checker has passed
every 0.01 rad of the result.

---

## 2. STOMP: no gradient

STOMP (Kalakrishnan, Chitta, Theodorou, Pastor and Schaal, 2011) repeats four steps:

1. **Make noisy copies.** Draw 8 paths by adding *smooth* noise to the current one (covariance $`R^{-1}`$, with $`R`$
   the second-difference matrix, so a noisy path still looks like a path). The current path is a ninth copy.
2. **Score every waypoint** of every copy with the cost.
3. **Weigh them.** At each waypoint, turn the scores into probabilities. Cheap copies are likely, dear ones unlikely:

```math
P_k = \frac{e^{-h\,(S_k - S_{\text{min}})/(S_{\text{max}} - S_{\text{min}})}}{\sum_j e^{-h\,(S_j - S_{\text{min}})/(S_{\text{max}} - S_{\text{min}})}},
\qquad \Delta q = \sum_k P_k\, \varepsilon_k
```

4. **Move** each waypoint by $`\Delta q`$, the probability-weighted noise, smoothed so the path moves as a whole.

Step 3 is the whole idea, and it is [`stomp_update`](../planners/stomp.py): it is this chapter's exercise. Nothing is
differentiated. The cost can be anything you can evaluate, even a count of colliding poses (Break it 1).

Run it on demo 00 (`try_stomp.py`, in *Run it* below): 2.19 rad in 1.7 s, collision-free. STOMP's weakness is the
noise itself: it can graze. Section 6 measures how often.

---

## 3. TrajOpt-lite: clearance as a constraint

TrajOpt (Schulman et al., 2013) does not follow a gradient with a step size. It writes the obstacles as
*constraints* and solves a convex problem inside a trust region, again and again:

1. **Linearize.** For every body point $`p`$ and waypoint $`q`$, the clearance is $`d \approx d_0 + J\,\Delta q`$, with
   $`J`$ the same Jacobian row as A1's gradient (`ObstacleCost.rows` returns $`d_0`$, $`J`$ and the margin).
2. **Solve** for the step $`\Delta q`$ that keeps $`d \ge \varepsilon`$ and keeps the path short, inside a box of
   $`\pm 0.1`$ rad. The constraint is a **penalty**: $`\mu \sum \max(0, \varepsilon - d)^2`$, so a convex least-squares
   solver (`scipy.optimize.least_squares`, already a dependency) handles it.
3. **Accept or shrink.** If the real cost went down, take the step and widen the box; if not, halve the box.
4. **Raise $`\mu`$** (×3, up to 10⁴) while any clearance is still short, so the path is pushed out of the margin.

Two details are the chapter's lessons, both found by failing:

- **The sweep.** A path of 8 waypoints can have every waypoint clear while the segments between them cut the slab
  (A1's Break it 2). TrajOpt checks each segment too: the clearance of the points *between* two waypoints (at a
  quarter, a half and three quarters of the way) is a row of the same problem. Without it, 8 waypoints give a path the
  checker rejects; with it, a free one.
- **A margin it cannot reach.** The start pose is 0.55 cm from the slab, and the ends cannot move, so a 5 cm margin
  there is impossible. Each row's margin is capped by its clearance at the start and goal. Without the cap the
  penalty grows to its limit chasing something no step can fix.

---

## 4. Compare them

```bash
python demos/14_optimization_planning.py
```

```text
method                                 compute       length   clearance     colliding    TOPP-RA
straight line (no planning)             0.00 s     1.57 rad     -9.2 cm   136 / 159       2.05 s
CHOMP from the straight line            2.03 s     2.36 rad     +4.9 cm     0 / 257       3.32 s
STOMP from the straight line            2.18 s     2.19 rad     +1.8 cm     0 / 242       2.53 s
TrajOpt-lite from the straight line     4.99 s     2.30 rad     +1.5 cm     0 / 252       3.39 s
RRT-Connect + smooth_path (the seed)    0.00 s     9.51 rad     +5.3 cm     0 / 993       7.12 s
seed + CHOMP                            2.41 s     7.70 rad     +4.5 cm     0 / 790       6.70 s
seed + TrajOpt-lite                     2.73 s     2.11 rad     +2.8 cm     0 / 228       3.01 s

plan, optimise, verify: kept the optimised path (2.11 rad)
```

(Compute times are the optimizer's; seeding adds the sampler's. Yours will differ by machine. TrajOpt-lite's
lengths and clearances can also move, by about 0.1 rad and 1 cm, across NumPy and SciPy versions: an older SciPy gave
2.18 rad, +2.6 cm for the straight-line row. The comparison does not depend on it.)

Read the last two rows against A1's Break it 4. CHOMP from the 9.51 rad seed ends at 7.70 rad. TrajOpt-lite from the
*same* seed ends at 2.11 rad, as short as anything started from the straight line. Same seed, same cost, a
stronger solver: the seed was forgotten.

---

## 5. Which side do you end on?

Is an optimizer *local*? Yes, but "local" has two parts, and they are easy to confuse.

**True local minima.** Put a disk on the straight line between two points in 2-D. A path can go above it or below it,
and between the two lies a hump: at the straight line, the cost is high and the slope pushes both ways. Start each
optimizer from a path that bulges a little above or a little below, and it ends on that side.

```bash
python demos/14_optimization_planning.py --toy
```

```text
seed bulge                  CHOMP           TrajOpt-lite                  STOMP
           middle height / clearance middle height / clearance middle height / clearance
     -0.30    -0.20 m /   +5.0 cm    -0.20 m /   +5.0 cm    -0.20 m /   +5.0 cm
     -0.15    -0.20 m /   +5.0 cm    -0.20 m /   +5.0 cm    -0.19 m /   +4.3 cm
     -0.05    -0.20 m /   +5.0 cm    -0.20 m /   +5.0 cm    -0.18 m /   +2.8 cm
     +0.05    +0.20 m /   +5.0 cm    +0.20 m /   +5.0 cm    +0.20 m /   +4.9 cm
     +0.15    +0.20 m /   +5.0 cm    +0.20 m /   +5.0 cm    +0.20 m /   +4.3 cm
     +0.30    +0.20 m /   +5.0 cm    +0.20 m /   +5.0 cm    +0.21 m /   +5.4 cm
```

Two plateaus, and no seed crosses between them: the seed picks the side, for all three optimizers. This is
the real thing. It is also exactly what RRT\* finds in chapter 05: different *homotopy classes*, different ways round.

**A solver that doesn't get far enough.** On the UR5 the story is less clean, and this chapter's first draft
had it wrong. A1's Break it 4 said CHOMP ended three times longer from the sampled seed "because it stays in the
seed's valley". The same CHOMP, given more iterations from that seed, keeps going: 7.70 rad after 600, 3.98 after
3,000, 2.30 after 10,000 ([A1's demo](../demos/A1_chomp_ur5.py) with `--budget`), and the final cost is the same
0.71 each time. There was no wall between the seed and the straight-line answer: CHOMP was just slow, and its
600-iteration budget stopped it on the way. TrajOpt-lite, a stronger solver, ends at 2.11 rad from all 24 seeds
tried on demo 00 (the seed's length ranges from 4 to 10 rad).

So there are two reasons an optimizer "stays near its start": a **wall** (a real local minimum, a different way
round) and a **budget** (it could get there, but not in the iterations it was given). Demo 00's scene has no wall for
this problem: one pillar's worth of detour is not a basin. To make the wall real on the UR5 we need an obstacle with
two separate ways through:

```bash
python demos/14_optimization_planning.py --windows 8       # about 3 minutes
```

```text
                    seed path       CHOMP, 3000 it                STOMP         TrajOpt-lite   (length, y where the arm passes the wall: >0.25 = through a window)
seed   1      5.96 rad 0.11 m      2.65 rad 0.16 m      2.66 rad 0.14 m      1.94 rad 0.16 m
seed   2      4.70 rad 0.11 m      2.39 rad 0.15 m      2.35 rad 0.15 m      1.94 rad 0.16 m
seed   3      5.01 rad 0.13 m      2.43 rad 0.16 m      2.42 rad 0.18 m      2.00 rad 0.16 m
seed   4      4.26 rad 0.50 m      2.30 rad 0.47 m      2.46 rad 0.41 m      1.82 rad 0.44 m
seed   5      6.01 rad 0.11 m      2.73 rad 0.15 m      2.65 rad 0.16 m      1.94 rad 0.16 m
seed   6      5.51 rad 0.18 m      2.89 rad 0.21 m     2.92 rad 0.21 m!      1.94 rad 0.15 m
seed   7      5.87 rad 0.11 m      2.50 rad 0.15 m      2.53 rad 0.16 m      1.94 rad 0.16 m
seed   8      5.01 rad 0.17 m      2.58 rad 0.19 m      2.60 rad 0.18 m      1.98 rad 0.16 m

from the straight line: CHOMP  1.86 rad 0.34 m
Paths that end below 0.25 m go round the wall's near end; those above it go through the low window.
```

A `!` marks a path the checker rejected (STOMP on seed 6). Started from the straight line instead, CHOMP goes through
the low window too (0.34 m): from a seed it is the *seed* that decides.

![Left: a disk on the line, three optimizers, seeds bulging up (solid) or down (dashed). Right: the UR5 and a wall, each seed's route before and after TrajOpt-lite](figures/14_optimization_planning.png)

*What to notice: on the left, every colored line stays on its seed's side. On the right, the wall has a low window
and is open at its near end (the arm swings in an arc past that end). In the table, 7 of 8 seeds go round the end and one (seed 4)
goes through the low window; the figure plots three of them. Every solver keeps each seed's route: no point crosses
the 0.25 m lines.* They still shorten the path a great deal (4–6 rad to about 2): the *route* is kept, the *length* is not.

> [!NOTE]
> **What we did not find.** The wall has a second, high window (0.7–1.0 m). No seed or optimizer used it: arms
> going "high" went round the near end instead. We tried single pillars of several heights and widths first
> (pillars 0.5 and 0.9 m tall, 0.12 and 0.16 m wide): all of them gave one answer from every seed. A real basin on a
> 6-joint arm takes a geometry like this wall; it is not a property of every obstacle.

---

## 6. How often does each work?

```bash
python demos/14_optimization_planning.py --sweep 12      # about 10 minutes
```

```text
problem  1: CHOMP   3.61 rad solved | STOMP   3.30 rad solved | TrajOpt-lite   3.12 rad solved
problem  2: CHOMP   6.09 rad solved | STOMP   5.74 rad FAILED | TrajOpt-lite   5.70 rad solved
problem  3: CHOMP   6.42 rad solved | STOMP   5.76 rad FAILED | TrajOpt-lite   6.11 rad solved
problem  4: CHOMP   5.76 rad solved | STOMP   5.82 rad FAILED | TrajOpt-lite   5.61 rad solved
problem  5: CHOMP   6.18 rad solved | STOMP   6.17 rad solved | TrajOpt-lite   6.19 rad solved
problem  6: CHOMP   6.79 rad FAILED | STOMP   5.86 rad FAILED | TrajOpt-lite   6.79 rad solved
problem  7: CHOMP   8.66 rad solved | STOMP   8.54 rad FAILED | TrajOpt-lite   8.68 rad solved
problem  8: CHOMP   7.10 rad solved | STOMP   6.38 rad FAILED | TrajOpt-lite   7.06 rad solved
problem  9: CHOMP   8.86 rad solved | STOMP   8.23 rad FAILED | TrajOpt-lite   8.71 rad solved
problem 10: CHOMP   5.52 rad solved | STOMP   5.45 rad solved | TrajOpt-lite   5.43 rad solved
problem 11: CHOMP   6.13 rad solved | STOMP   6.05 rad solved | TrajOpt-lite   6.13 rad solved
problem 12: CHOMP   5.41 rad solved | STOMP   5.25 rad solved | TrajOpt-lite   5.19 rad solved
CHOMP          11 / 12 solved, median 1.8 s
STOMP           5 / 12 solved, median 1.7 s
TrajOpt-lite   12 / 12 solved, median 1.8 s
```

| 12 solvable problems, from the straight line | Solved by the checker | Median time (yours will differ) |
|---|---:|---:|
| CHOMP (600 iterations) | **11 / 12** | 1.8 s |
| STOMP (100 iterations, 8 copies) | **5 / 12** | 1.7 s |
| TrajOpt-lite | **12 / 12** | 1.8 s |

Read the table with care. These are 12 problems on one scene, and the count moves with the solver's settings:
TrajOpt-lite solves 11 of 12 with 10 solver iterations per step instead of 6 (the failure is a stationary point
9 cm short of its margin). STOMP's failures are all grazes next to the fixed start, 0.55 cm above the slab: its noise
cannot tell a 1 mm touch from a clear pass. What does not move: **success is not a given for any of them, and the
checker's verdict is the only one that counts.** None of the three beat sampling's reliability (A1: 12 / 12).

---

## 7. When to use which

| Situation | Use | Why |
|---|---|---|
| You need *a* path in an unfamiliar scene | **Sampling** (RRT-Connect + `smooth_path`) | It keeps trying; optimizers stop in the first valley |
| The cost is not smooth, or is a simulator or a count | **STOMP** | It needs only the cost's value |
| Obstacles must be *constraints*, with margins you control | **TrajOpt-lite** (or TrajOpt, Drake, GuSTO) | The clearance enters as a row, not a price |
| Path quality matters, and you have a first path | **Plan, optimise, verify** | The checker decides: keep the optimized path, or fall back to the seed |
| A free path to the *other* side of an obstacle | **Sampling**, or optimize from several seeds | An optimizer does not cross a hump |

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/14_optimization_planning.ipynb)

The notebook walks through the demo's toy world and the UR5 comparison step by step, with small plots and one cell to change and predict. The timings it
prints depend on your machine.

*Not in the browser beta: this notebook uses toppra (through demo A1's time parameterization), which has no browser build, so use Colab or a local install.*

```bash
python demos/14_optimization_planning.py              # section 4's table (about 20 s)
python demos/14_optimization_planning.py --toy        # section 5's disk
python demos/14_optimization_planning.py --windows 8  # section 5's wall
python demos/14_optimization_planning.py --sweep 12   # section 6 (about 10 minutes)
```

To see STOMP alone, save this as `try_stomp.py` and run it:

```python
ROLLOUTS, NOISE, ITERATIONS = 8, 0.1, 100   # Break it: change ONE of these

import importlib
from core.robot_model import UR5RobotModel
from planners import compute_path_length
from planners.chomp import ObstacleCost
from planners.stomp import stomp

demo00 = importlib.import_module("demos.00_start_here")
checker = demo00.SCENE.apply_collision(UR5RobotModel())
result = stomp(checker, demo00.Q_START, demo00.Q_GOAL, rollouts=ROLLOUTS, noise=NOISE, iterations=ITERATIONS, seed=0)

worst = min(ObstacleCost(checker).clearances(q).min() for q in result.path)
print(f"{result.seconds:.1f} s, path {compute_path_length(list(result.path)):.2f} rad, "
      f"cost {result.cost_history[0]:.1f} -> {result.cost_history[-1]:.2f}")
print(f"closest waypoint clearance: {worst * 100:+.1f} cm")
print("collision-free every 0.01 rad:", result.collision_free)
```

```text
1.7 s, path 2.19 rad, cost 36.5 -> 1.06
closest waypoint clearance: +0.5 cm
collision-free every 0.01 rad: True
```

> [!TIP]
> **Break it.** Change one value in the first line, predict, then run.
>
> 1. **Remove the noise:** `NOISE = 0.0`. **You should see** the straight line back (1.57 rad, `-9.1 cm`, `False`):
>    with no noisy copies, every copy *is* the path, and there is nothing to average.
> 2. **Too much noise:** `NOISE = 1.0`. **You should see** `True` but a longer path (2.82 rad): big jumps find a way
>    out, and the average of big jumps is a loose path.
> 3. **Fewer copies:** `ROLLOUTS = 2`. **You should see** about the same path (2.19 rad) in half the time (0.8 s):
>    on this problem a few copies are enough.
> 4. **No gradient at all:** score a path by *how many poses collide* (a 0/1 cost: no slope, no distance), with the
>    script below. **You should see** 33 colliding waypoints on the straight line become 0 after STOMP (seed 0; other
>    seeds leave 0 or 1, and the checker still has the last word). CHOMP and TrajOpt could not even start on this cost.

The script for Break it 4:

```python
import importlib
import numpy as np
from core.robot_model import UR5RobotModel
from planners.chomp import resample
from planners.stomp import stomp_path

demo00 = importlib.import_module("demos.00_start_here")
robot = UR5RobotModel()
checker = demo00.SCENE.apply_collision(robot)

def hits(q):                      # 1 if the pose collides, else 0
    return np.array([float(checker.in_collision(row)) for row in q])

line = resample(np.array([demo00.Q_START, demo00.Q_GOAL]), 40)
path, _ = stomp_path(hits, demo00.Q_START, demo00.Q_GOAL, bounds=robot.joint_limits(), seed=0)
print(int(hits(line[1:-1]).sum()), "->", int(hits(path[1:-1]).sum()), "colliding waypoints of 38")
```

---

## Check yourself

```bash
python -m exercises check 14      # write STOMP's probability-weighted update; the check then plans demo 00 with it
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>STOMP uses no gradient. Why does it still beat a random search?</strong></summary>

**Because the noise is smooth and the average is weighted.** Each iteration tries 8 smooth variations of a whole
path, and moves toward the ones that were cheap *at each waypoint*. A random search would throw away every try but the
best; STOMP combines the good parts of all of them.

</details>

<details>
<summary><strong>CHOMP from a sampled seed ended 7.70 rad long and from the straight line 2.36 rad. Was that a local minimum?</strong></summary>

**Not on demo 00.** Given 10,000 iterations instead of 600, CHOMP from the same seed reaches 2.30 rad. The seed was not
a basin; CHOMP's budget ran out. The two-window wall and the 2-D disk are the real basins.

</details>

<details>
<summary><strong>TrajOpt-lite's result passes its own cost but the checker rejects it. Which one do you believe?</strong></summary>

**The checker.** The cost sees waypoints and a few points in between; the checker tests every 0.01 rad. A path the
checker rejects is returned and labelled `collision_free = False`, and `plan()` returns `None`, as for CHOMP.

</details>

## Exercises

1. **Hybrid planner.** Write `plan(start, goal)` that runs RRT-Connect + `smooth_path`, then `trajopt` from that path,
   and keeps the optimized path only if `collision_free`. How often does the fallback to the seed happen on the
   sweep's problems?
2. **Noise vs rollouts.** On demo 00, run STOMP for `NOISE` in 0.05, 0.1, 0.2 and `ROLLOUTS` in 2, 8, 16 over 10 seeds.
   Which setting is collision-free most often, and which gives the shortest path?
3. **Make a basin.** In 2-D, place two disks so that the straight line passes between them, and find the widest
   bulge for which TrajOpt-lite from the seed still goes round the *outside*. What decides it?
4. **Why does the penalty grow?** Fix $`\mu`$ at 10⁴ from the first iteration. What happens to the first step, and why
   does the course start small?

## Further reading

- M. Kalakrishnan et al., "STOMP: Stochastic trajectory optimization for motion planning", ICRA 2011.
- J. Schulman et al., "Motion planning with sequential convex optimization and convex collision checking", IJRR 33(9),
  2014 (TrajOpt).
- N. Ratliff et al., "CHOMP", ICRA 2009 (appendix A1).
- J. Nocedal and S. J. Wright, *Numerical Optimization*, 2nd ed. 2006, chapter 4 (trust regions) and chapter 15
  (penalty methods).
- MoveIt ships both CHOMP and STOMP as planners; Drake and TrajOpt cover the constrained version.

---

**Previous:** [13 Informed RRT*](13_informed_rrt_star.md) ·
**Next:** [15 Why production planners are so much faster](15_production_speed.md)
