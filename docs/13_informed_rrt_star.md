# Informed RRT*: Sample Only Where a Shorter Path Can Still Be

> The first path RRT* finds is only an upper bound. Once you have it, most of the space can no longer
> hold a better path, and an informed planner stops sampling there.

## At a glance

- **Explain** why every point of a shorter path lies inside an ellipse (an ellipsoid in 6-D) whose foci are the start
  and the goal, and how much of the joint box that ellipsoid covers.
- **Compute** a uniform sample inside it: a point in the unit ball, stretched, turned and moved.
- **Predict** what informed sampling fixes (where the samples go) and what it does not (the first path, and a fixed
  rewiring radius with a 5-neighbour cap).
- **Time:** ~40 min reading + ~20 min experiments. **Prerequisites:** [05 Sampling-based planning](05_sampling_based_planning.md)
  (RRT\*, and its "How far from optimal?" box), [06 Path smoothing](06_path_smoothing.md) (why raw and smoothed
  lengths differ). This chapter is optional: the main path ends with chapter 12.

[Watch the 42-second clip](https://autonomics-labs.github.io/arm-planning-videos/#13-informed-rrt-star): *Keep sampling, but only where it can help*, narrated, with captions.

---

## 1. The first path is an upper bound

RRT\* returns a path of some length $`c_{best}`$. That number says nothing about how short the shortest path is. It
only says the shortest path is *no longer* than $`c_{best}`$. The other side is the straight line from start to goal,
which is a **lower bound** $`c_{min} = \lVert q_g - q_s \rVert`$ even when an obstacle blocks it. On demo 00's scene
the base turns 90°, so $`c_{min}`$ = 1.571 rad. The shortest path anyone has found is 1.86 rad
([chapter 05's box](05_sampling_based_planning.md)).

Between those two sits the first path: **6.11 rad** on seed 1, 6.55 on seed 2, 6.24 on seed 3. That is about four
times the lower bound. Chapter 05's `rrt_star` also stops 50 iterations after it finds its first path
(`refine_iters`), so on the curve below it draws a single point and then nothing: the cost never improves.

An **anytime** planner keeps going and keeps improving the best path it has. The question is where to spend the
samples.

---

## 2. Where can a shorter path be?

Suppose a path of length less than $`c_{best}`$ goes through a point $`x`$. It runs from $`q_s`$ to $`x`$ and on to
$`q_g`$. Each half is at least as long as the straight line between its ends (the triangle inequality), so

```math
\lVert x - q_s \rVert + \lVert x - q_g \rVert \;\le\; c_{best}
```

That is the definition of an **ellipse** with the start and the goal as foci (in 6-D, an ellipsoid). It is
$`c_{best}/2`$ long along the start–goal line and $`\sqrt{c_{best}^2 - c_{min}^2}\,/2`$ wide in every other
direction. A sample outside it cannot be part of a path shorter than the one you have, so drawing it is wasted work.

![Left: a 2-joint arm's C-space with a dashed and a solid ellipse and 300 uniform and 300 informed samples; right: path length against collision checks for rrt_star as shipped, the same loop kept going with uniform samples, and Informed RRT*](figures/13_informed_rrt_star.png)

*What to notice:* **left,** the grey uniform samples land all over the square; the blue informed ones land only in
the dashed ellipse for the first path (3.55 rad). The solid ellipse is the one for the best path (3.18 rad): it is
smaller, and each better path shrinks it. **Right,** the median over 3 seeds, in the same loop with the same random
numbers. The orange × is `rrt_star` as shipped, which stops at 1.8k checks with 6.24 rad. Uniform sampling (dashed)
is still at 6.24 rad after 6,000 checks; informed sampling is at 4.89 rad. The curves start at 3k checks because that
is when all three seeds have a path. (Run longer and uniform sampling does start to drop, slowly: `--seeds 3
--iters 5000` in *Run it* shows it.)

---

## 3. Sampling inside it

Uniform in a box is easy. Uniform in an ellipsoid takes four steps, and
[`informed_sample`](../planners/informed.py) does them in turn:

1. **A point in the unit ball.** Take a random direction (a normal vector, divided by its length) and a radius of
   $`U^{1/n}`$, where $`U`$ is uniform in $`[0, 1)`$ and $`n`$ is the number of joints. The $`1/n`$ is what makes the
   points uniform: in 6-D almost all of a ball's volume is near its surface, and a plain $`U`$ would crowd the centre (half the points would fall in the inner 1/64 of the volume).
2. **Stretch** the first axis to $`c_{best}/2`$ and every other axis to $`\sqrt{c_{best}^2 - c_{min}^2}\,/2`$.
3. **Turn** the long axis to point from the start to the goal. The course uses one Householder reflection
   (`rotation_to_axis`): a reflection through the plane halfway between the first axis and the target axis, six lines
   of NumPy, no SVD.
4. **Move** the centre to the midpoint $`(q_s + q_g)/2`$.

A sample can land outside the joint limits. `informed_rrt_star` throws it away and draws again (up to 100 times, then
falls back to a uniform sample), so a clipped ellipsoid is still sampled uniformly.

---

## 4. Why it matters more in 6-D

Chapter 05 said the volume of a box explodes with the number of joints. Here the useful volume *collapses*. At
the first path (6.11 rad) the ellipsoid is already 1 in 17 of the one-turn box, and it shrinks fast as the path
improves. Each row is $`\text{box volume} / \text{ellipsoid volume}`$ for demo 00's start and goal
(`ellipsoid_volume_ratio`; it does not clip the ellipsoid to the box, so these are lower limits on "1 in"):

| $`c_{best}`$ [rad] | demo 00's own box (±2π): 1 in | the one-turn box (±π): 1 in |
|---|---|---|
| 6.0 | 624 | 20 |
| 4.0 | 9,049 | 283 |
| 3.0 | 74,520 | 2,329 |
| 2.0 | 4,192,851 | 131,027 |
| 1.86 | 13,369,062 | 417,783 |

Uniform sampling hits a path that short once in millions of tries. Informed sampling only looks where such a path
can be.

---

## 5. Informed RRT*

[`informed_rrt_star`](../planners/informed.py) is chapter 05's `rrt_star` with three changes, all opt-in keywords
that leave the default untouched:

1. `anytime=True`: do not stop 50 iterations after the first path; run all `max_iters` iterations.
2. `sampler=…`: after the first path, draw each sample from `informed_sample(q_start, q_goal, c_best)` instead of the
   whole box. Until then, sample uniformly (there is no ellipsoid yet).
3. Record `(time, iteration, checks, cost)` every time the best cost improves, so the curve exists.

The rest is `rrt_star`: nearest node, steer, best parent, rewire, goal bias. Because the only difference between the
*kept going, uniform* run and the *informed* run is the sampler, a gap between their curves is the sampler's doing.

---

## 6. What informed sampling does not fix

- **The first path.** Before there is a $`c_{best}`$, there is no ellipsoid. On seed 1 both runs find their first
  path at the same 3,031 collision checks.
- **The rewiring radius and the 5-neighbour cap.** `rrt_star` here rewires within a fixed radius and to at most 5
  neighbours, so it is not asymptotically optimal (chapter 05's glossary entry). Informed sampling puts the
  samples in the right place, and the loop still can't use them all. The Break it below lifts the cap.
- **OMPL's version.** `og.InformedRRTstar` shrinks its radius properly. It also needs a first path first, and on
  the one-turn box it sometimes does not find one in the demo's 5 s (`--ompl`, in *Run it*).

---

## 7. BIT*: batches and a graph

**BIT\*** (Batch Informed Trees; Gammell, Srinivasa and Barfoot, 2015) takes the same ellipse and changes the search
inside it. It draws a **batch** of samples inside the ellipse and treats them as an implicit graph: every sample is
a vertex, and the edges are not checked until needed. It keeps a queue of edges ordered by a lower bound on the length
of the best path through each edge, and always expands the most promising edge, as A\* does on a graph. When the
queue is empty it adds a new, denser batch inside the shrunken ellipse and carries on.

It is PRM plus A\* (chapter 05) with Informed RRT\*'s ellipse, so each batch refines the last. The course does not
implement it: a readable BIT\* needs an implicit graph, two queues, lazy edge checking and pruning, and the lesson
is the same ellipse. The demo measures OMPL's `BITstar` next to ours (*Run it*). Pick BIT\* over Informed RRT\* when
the planner may run for a while and you want a short path; pick RRT-Connect and smoothing when you want any path
fast (chapters 05 and 06).

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/13_informed_rrt_star.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/13_informed_rrt_star.ipynb) *(the first visit downloads about 55 MB)*
The companion notebook, [13_informed_rrt_star.ipynb](../notebooks/13_informed_rrt_star.ipynb), runs the demo's three
variants and then takes the idea apart: the ellipsoid in 2-D, the radius $`U^{1/n}`$, the volume table, and a cell to change and predict.
It takes about 10 seconds.

```bash
python demos/13_informed_rrt_star.py                          # seed 1, one-turn box: a few seconds
python demos/13_informed_rrt_star.py --seeds 3 --iters 5000   # three seeds, the table below
python demos/13_informed_rrt_star.py --ompl                   # adds OMPL's Informed RRT* and BIT* (needs OMPL)
python demos/13_informed_rrt_star.py --plot curves.png --seeds 5
python tools/make_figures.py --only 13                        # redraw this chapter's figure
```

The first command prints (times vary by machine; the checks and lengths do not):

```text
=== Chapter 13: Informed RRT* on demo 00's scene ===
box: one turn per joint (±π); 2000 iterations per run; straight line (blocked) 1.57 rad, shortest found 1.86 rad

seed 1: path length [rad] after this many collision checks
                          first path    5,000   10,000   15,000   free at 0.01 rad
  rrt_star as shipped     6.11@3,373    6.11    6.11    6.11   True  (0.3 s)
  kept going, uniform     6.11@3,031    5.95    5.81    5.81   True  (0.7 s)
  informed                6.11@3,031    4.89    4.89    4.65   True  (1.0 s)
  informed sampling draws from 1 in 17 of the box at the first path (6.11 rad), 1 in 119 at the last (4.54 rad)
  (as shipped, 'first path' is the path it stopped with, and its checks the total it spent)
```

The table shows the length after 15,000 checks (informed: 4.65 rad). The last line's "last" is the best path after
all 2,000 iterations, which run past 15,000 checks, so it is shorter (4.54 rad).

With `--seeds 3 --iters 5000`, the lengths after 15,000 checks are:

| Seed | `rrt_star` as shipped | kept going, uniform | informed |
|---|---|---|---|
| 1 | 6.11 | 5.81 | 4.65 |
| 2 | 6.55 | 6.09 | 3.84 |
| 3 | 6.24 | 6.24 | 4.36 |

Every final path is collision-free at 0.01 rad (the last column of the demo). The default box is the one-turn box so
that it runs in seconds; `--full` uses demo 00's own box (joints to ±2π) and takes about 1.5 minutes a seed.

With `--ompl`, two more rows appear: OMPL's planners get a **time** budget (1 s and 5 s), not a count of checks, so
these two vary with the machine. On the author's laptop, BIT\* printed 2.45 and 2.51 rad, and OMPL's Informed RRT\*
printed 7.43 rad at 1 s and no path at 5 s.

> [!TIP]
> **Break it.** Informed sampling puts the samples where a better path can be. Does the loop use them? Save this as
> `try_informed.py` in the repo root and run `python try_informed.py` (about 15 s):
>
> ```python
> INFORMED, MAX_NEIGHBORS = True, 5          # Break it: change ONE of these
>
> import importlib
> from planners import compute_path_length, informed_rrt_star
> d = importlib.import_module("demos.13_informed_rrt_star")
> space = d.make_space(full=False)
> row = []
> for seed in (1, 2, 3):
>     path, _ = informed_rrt_star(space, d.demo00.Q_START, d.demo00.Q_GOAL, seed=seed, max_iters=5000, timeout=1e9,
>                                 informed=INFORMED, max_neighbors=MAX_NEIGHBORS)
>     row.append(round(compute_path_length(path), 2))
> print(f"informed={INFORMED}, max_neighbors={MAX_NEIGHBORS}:", row)
> ```
>
> As written it prints `informed=True, max_neighbors=5: [3.28, 3.63, 4.26]` (seeds 1, 2, 3).
>
> 1. **Change:** `MAX_NEIGHBORS = 20`. **Predict:** does the plateau move? **Then run:** the script.
>    **You should see:** `[2.66, 2.67, 2.82]`. The samples were already in the right place; the 5-neighbour cap kept
>    the loop from using them.
> 2. **Change:** `INFORMED, MAX_NEIGHBORS = False, 20`. **Predict:** is the bigger cap enough on its own?
>    **Then run:** the script. **You should see:** `[5.53, 5.01, 4.93]`. Uniform samples mostly land where no
>    shorter path can be, so more neighbours do not help much: the sampler and the cap each fix a different half.

---

## Check yourself

```bash
python -m exercises check 13      # write informed_sample(); the last check plugs it into rrt_star
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Does informed sampling find the first path sooner?</strong></summary>

**No.** Until there is a path there is no $`c_{best}`$, so there is no ellipsoid: both runs sample uniformly. On
seed 1, uniform and informed found the first path at the same 3,031 collision checks.

</details>

<details>
<summary><strong>A point inside the ellipsoid: does it lie on a shorter path?</strong></summary>

**Not necessarily.** The inequality is *necessary*: a point outside cannot be on a shorter path. A point inside may
still be in collision, or every route through it may be blocked. The ellipsoid says where to look, not what is there.

</details>

<details>
<summary><strong>Why is the radius of a unit-ball sample $`U^{1/n}`$ and not $`U`$?</strong></summary>

**Volume grows like $`r^n`$.** In 6-D, half of a ball's volume lies beyond $`r = 0.89`$, so uniform points sit near
the surface. A plain $`U`$ puts half of the points in $`r < 0.5`$, which holds only 1/64 of the
volume, so the samples crowd the centre.

</details>

<details>
<summary><strong>Why does `rrt_star` as shipped draw one point and not a curve?</strong></summary>

**It stops.** It runs 50 more iterations after its first path (`refine_iters`) and returns. The curve is one point,
the path it stopped with, at the number of checks it spent. Informed RRT\* keeps going and records every improvement.

</details>

## Exercises

1. **A shrinking radius.** Karaman and Frazzoli's RRT\* uses a rewiring radius that shrinks like
   $`(\log n / n)^{1/d}`$. Replace `rrt_star`'s fixed radius with it (as an opt-in keyword) and rerun the Break it:
   does it lift the plateau as `max_neighbors=20` does, and does it cost more checks?
2. **Clipping.** As $`c_{best}`$ shrinks, what fraction of informed samples does the joint box reject on demo 00's
   full box? Count them in `informed_sample` and plot the fraction against $`c_{best}`$.
3. **One batch of BIT\*.** On the 2-joint scene of chapter 05, draw 200 samples inside the ellipse of a first path,
   link each to its 8 nearest, and run A\* from the start. Is the path shorter than the first one?

## Further reading

- J. Gammell, S. Srinivasa, T. Barfoot, *Informed RRT\*: Optimal sampling-based path planning focused via direct
  sampling of an admissible ellipsoidal heuristic* (IROS 2014): the ellipsoid and the direct sampling this chapter uses.
- J. Gammell, T. Barfoot, S. Srinivasa, *Batch Informed Trees (BIT\*)* (ICRA 2015): section 7's batches and edge queue.
- S. Karaman, E. Frazzoli, *Sampling-based algorithms for optimal motion planning* (IJRR 2011): RRT\*, and the shrinking
  radius that makes it asymptotically optimal (already cited in chapter 05).

---

**Previous:** [12 From this course to a production robot](12_production_robot.md) ·
**Next:** [14 Optimization-based planning beyond CHOMP](14_optimization_planning.md).
