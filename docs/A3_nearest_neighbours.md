# Nearest Neighbours: The Hidden Cost of Big Trees

> Every RRT iteration starts with one innocent question: *which node is closest?* Ask it 20,000 times and it
> is most of what your planner does.

This appendix explains why nearest-neighbour search, not collision checking, takes over a sampling planner's
time once its tree gets big, and the three answers to it: brute force (what this repo's from-scratch planners
do), k-d trees, and GNAT (what OMPL uses).

## At a glance

- **Measure** where a from-scratch RRT spends its time, and watch nearest-neighbour search grow from about a fifth
  of it to nearly three quarters as the tree grows.
- **Compare** brute force, a k-d tree and GNAT, and predict which one wins for a given dimension and tree size.
- **Explain** why a k-d tree built once is not enough for a tree that grows by one node per iteration.
- **Time:** ~15 min reading + ~10 min experiment. **Prerequisites:** [05 Sampling-based planning](05_sampling_based_planning.md).

---

## 1. The Question Every Iteration Asks

Look at the RRT loop from [Chapter 05](05_sampling_based_planning.md):

```
q_rand = sample()
q_near = nearest(tree, q_rand)      <- this line
q_new  = steer(q_near, q_rand)
if edge_free(q_near, q_new): tree.add(q_new)
```

Every planner in the course asks some version of it:

* **RRT and RRT-Connect:** the single nearest node to every sample.
* **RRT\*:** every node within a radius of the new node (here at most 5 of them), to choose a parent and to rewire.
* **PRM:** the k nearest roadmap nodes of every node (here k = 12, within a distance cap), to link the roadmap.

Collision checking is expensive per call (tens of microseconds for the UR5 here). Nearest-neighbour search starts
almost free and gets slower with every node you add. Somewhere the two curves cross.

---

## 2. Brute Force: What `planners/scratch.py` Does

`Tree.nearest` in [`planners/scratch.py`](../planners/scratch.py) measures the distance to every node and keeps the
smallest:

```python
def nearest(self, q):
    dists = np.linalg.norm(np.asarray(self.nodes) - q, axis=1)
    return int(np.argmin(dists))
```

It is correct, short and readable, which is why the course uses it. But:

* One query costs time proportional to the number of nodes, n.
* A run that grows the tree to n nodes asks about n queries, so the whole run costs about n², quadratic.
* There is a hidden constant: `np.asarray(self.nodes)` copies the whole Python list of nodes into a fresh array
  on *every* call. The experiment below shows that copy costs several times more than the distance arithmetic.

---

## 3. k-d Trees: Split on One Coordinate at a Time

A k-d tree (Bentley, 1975) sorts points into boxes: split all points at the median of joint 1, split each half at
the median of joint 2, and so on, cycling through the coordinates. A query walks down to the box that contains
it, then only visits neighbouring boxes that *could* hold something closer than the best point so far.

* In low dimensions a query visits a handful of boxes, roughly log n work instead of n.
* In high dimensions almost every box is "close enough" to visit, and the k-d tree degrades to brute force with
  extra bookkeeping. The rule of thumb is that it pays off while n is much larger than 2^d.
* It splits on coordinates, so a plain k-d tree assumes Euclidean distance on them. A joint that wraps around
  (+179° is next to −179°) needs a periodic tree: SciPy's `cKDTree(angles % (2 * np.pi), boxsize=2 * np.pi)`. A
  weighted joint metric needs each coordinate scaled by the square root of its weight first. A general metric, one
  that only exists as `distance(a, b)` (poses, mixed state spaces), needs a structure like GNAT.
* The common implementations, such as SciPy's `cKDTree`, are built once for a fixed set of points. A planner's
  tree grows by one node per iteration, and rebuilding after every node costs more than brute force.

---

## 4. GNAT: What OMPL Uses

OMPL's planners use a **GNAT** (Geometric Near-neighbor Access Tree, Brin 1995) for nearest-neighbour search by
default (`ompl::NearestNeighborsGNAT`; since OMPL 1.1 a faster non-thread-safe variant is picked automatically for
single-threaded planners). Instead of splitting on coordinates, a GNAT:

1. picks a few **pivot** nodes and puts every other node in the group of its closest pivot,
2. remembers, for every pair of groups, the smallest and largest distance from one group's pivot to the other
   group's members,
3. at query time measures the distance to each pivot and uses the **triangle inequality** to skip every group
   that cannot contain anything closer than the best node found so far, recursing into the rest.

Why this matters for robots:

* It never looks at coordinates, only at `distance(a, b)`. Any metric works: wrapped joint angles, weighted
  joints, SE(3) poses, compound state spaces. That is exactly OMPL's situation, since every state space defines
  its own distance.
* It accepts nodes one at a time, which is what a growing tree needs.
* Like every exact method, it still slows down in high dimensions, just later than a k-d tree.

You can swap the structure in OMPL: planners such as RRT and PRM accept any `NearestNeighbors` implementation,
including a plain linear search.

---

## 5. Takeaway

* For small trees (hundreds of nodes) brute force wins: no structure to build or maintain.
* For big trees in a handful of dimensions a spatial index wins by orders of magnitude, but only if it can grow
  with the tree.
* For general state spaces (poses, mixed spaces) you need a structure that only uses the distance function.
  That is why OMPL defaults to GNAT.

---

## Run it

The script below times one query three ways as the tree grows (part 1), then runs the repo's own scratch RRT among
[demo 00](../demos/00_start_here.py)'s three obstacles and measures how much of its time goes to `nearest()`
(part 2). The goal is the demo's, but with a short step (0.3 rad) and no goal bias, so the tree keeps growing
instead of finishing early. Save it as `try_nearest.py` in the repo root and run `python try_nearest.py`
(about a minute):

```python
import time

import numpy as np
from scipy.spatial import cKDTree

from core.collision_manager import Box, ShapeCollisionManager, Sphere
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import scratch
from planners.scratch import Tree

DIM = 6                 # Break it: try 30
REBUILD_KDTREE = False  # Break it: rebuild the k-d tree before every query, as a growing tree would need
STEP_SIZE = 0.3         # Break it: try None (scratch.rrt's default step, much longer)


def microseconds_per_call(f, args):
    best = float("inf")
    for _ in range(3):  # best of 3: other programs on your machine add noise
        start = time.perf_counter()
        for a in args:
            f(a)
        best = min(best, time.perf_counter() - start)
    return best / len(args) * 1e6


# Part 1: one nearest-neighbour query, three ways, as the tree grows.
rng = np.random.default_rng(0)
queries = rng.uniform(-np.pi, np.pi, (200, DIM))
for n in [100, 1_000, 10_000, 100_000]:
    tree = Tree.rooted_at(np.zeros(DIM))
    for q in rng.uniform(-np.pi, np.pi, (n - 1, DIM)):
        tree.add(q, 0, 0.0)
    stacked = np.asarray(tree.nodes)
    kd = cKDTree(stacked)
    query = (lambda q: cKDTree(stacked).query(q)) if REBUILD_KDTREE else kd.query
    print(f"n={n:>7,}  Tree.nearest {microseconds_per_call(tree.nearest, queries):8.0f} us"
          f"   same math on a ready array {microseconds_per_call(lambda q: np.argmin(np.linalg.norm(stacked - q, axis=1)), queries):7.0f} us"
          f"   k-d tree {microseconds_per_call(query, queries):7.0f} us")

# Part 2: a real scratch RRT among demo 00's obstacles. How much of its time is nearest()?
robot = UR5RobotModel(collision_manager=None)
robot.set_collision_manager(ShapeCollisionManager(robot, shapes=[
    Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])),
    Box(np.array([0.15, 0.38, 0.38]), np.array([0.06, 0.08, 0.55])),
    Sphere(np.array([0.3, 0.3, 0.42]), 0.07)]))
space = JointStateSpace(robot)
print(f"one collision check: {microseconds_per_call(space.is_valid, [space.sample_uniform(rng) for _ in range(200)]):.0f} us")

spent = [0.0]
brute_force = Tree.nearest
def timed_nearest(self, q):
    start = time.perf_counter()
    index = brute_force(self, q)
    spent[0] += time.perf_counter() - start
    return index
Tree.nearest = timed_nearest

q_start = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])  # demo 00's start and goal
q_goal = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
for iterations in [1_000, 5_000, 20_000]:
    spent[0] = 0.0
    start = time.perf_counter()
    path, stats = scratch.rrt(space, q_start, q_goal, step_size=STEP_SIZE, goal_bias=0.0,
                              max_iters=iterations, timeout=600, seed=1)
    total = time.perf_counter() - start
    print(f"RRT, {stats['iterations']:>6,} iterations: {total:6.2f} s, nearest() {100 * spent[0] / total:3.0f} % of it,"
          f" {stats['collision_checks']:,} collision checks, path found: {path is not None}")
```

```text
n=    100  Tree.nearest       13 us   same math on a ready array       4 us   k-d tree       6 us
n=  1,000  Tree.nearest      133 us   same math on a ready array      17 us   k-d tree       7 us
n= 10,000  Tree.nearest      975 us   same math on a ready array     131 us   k-d tree       8 us
n=100,000  Tree.nearest    10770 us   same math on a ready array    1341 us   k-d tree       9 us
one collision check: 34 us
RRT,  1,000 iterations:   0.16 s, nearest()  19 % of it, 2,131 collision checks, path found: False
RRT,  5,000 iterations:   1.44 s, nearest()  43 % of it, 8,827 collision checks, path found: False
RRT, 20,000 iterations:   7.35 s, nearest()  73 % of it, 32,261 collision checks, path found: False
```

Timings move by 2× or more from run to run (other programs share your CPU), so read the trends, not the digits. The
collision-check counts are seeded and come out exactly the same every time. What to notice:

* **Brute force grows linearly:** 100× more nodes, about 100× slower per query. From about 1,000 nodes, one
  `Tree.nearest` call costs more than a collision check.
* **The list-to-array copy is most of it:** the same arithmetic on an array that already exists is about 7–8×
  faster. Brute force does not have to be this slow.
* **The k-d tree barely notices n:** it stays around 10 µs from 100 nodes to 100,000, so at 100,000 nodes it is
  roughly 1,000× faster than `Tree.nearest`.
* **In the real RRT** the share of time in `nearest()` climbs from about a fifth (1,000 iterations) to about two
  fifths (5,000) to nearly three quarters (20,000), while each iteration's collision work stays about the same.

> [!TIP]
> **Break it.** Change ONE of the three settings at the top of `try_nearest.py`, predict, then run.
>
> 1. **Change:** `DIM = 30`. **Predict:** does the k-d tree keep its lead in 30 dimensions? **You should see**
>    it lose it: around 200 µs at 10,000 nodes and about 6,500 µs at 100,000, now *slower* than the
>    ready-array brute force (about 3,000 µs). With 2^30 possible boxes and only 100,000 points, almost every box
>    is worth visiting.
> 2. **Change:** `REBUILD_KDTREE = True`, the cost a static k-d tree pays in a planner that adds a node every
>    iteration. **Predict:** still faster than brute force? **You should see** about 2,000 µs at 10,000 nodes and
>    26,000 µs at 100,000: slower than even `Tree.nearest` (about 1.5–3× here, depending on the machine). Building costs n log n; brute force is
>    only n. This is why OMPL's structure accepts nodes one at a time.
> 3. **Change:** `STEP_SIZE = None` (the scratch planner's default step, much longer than 0.3 rad here).
>    **Predict:** is nearest-neighbour search still the bottleneck? **You should see** the RRT reach the goal
>    only in the 20,000-iteration run, after **6,235 iterations** (16,975 collision checks), with `nearest()` at
>    only about 5–20 % of the time.
>    Long steps cross free space fast, so the tree never gets big, and collision checking (more checks per
>    longer edge) is the cost again. Nearest-neighbour search only dominates hard problems that need big trees.

## Check yourself

There is no auto-checked exercise for the appendices. Before each "Break it" variant, write down which column
you expect to win, then compare with the output. Then try Exercise 1 below: it says how to check your own answer (the same path and counts as before).

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Is a k-d tree always faster than brute force?</strong></summary>

**No.** For small trees (hundreds of nodes) brute force wins: there's nothing to build. In high dimensions almost every box is close enough to visit, and a k-d tree degrades toward brute force.

</details>

<details>
<summary><strong>Why not build a k-d tree once and use it for the whole plan?</strong></summary>

**The planner's tree grows by one node every iteration.** A static k-d tree would have to be rebuilt each time, and rebuilding costs more than brute force (this appendix's "Break it" 2).

</details>

<details>
<summary><strong>Why does OMPL use GNAT instead of a k-d tree?</strong></summary>

**GNAT splits by distance to pivot points, not by coordinates.** It works with any distance (including joints that wrap around) and degrades more gracefully in high dimensions, though like every exact method it still slows down eventually.

</details>

## Exercises

1. **Stop copying.** Change a copy of `Tree` so it keeps its nodes in a NumPy array that grows by doubling its
   capacity, and so `nearest()` never calls `np.asarray` on a list. Check it is a pure speed-up: with the same seed,
   `scratch.rrt` must return exactly the same path, iterations, collision checks and nodes as before. How much of the 20,000-iteration run's
   time does it save?

2. **A k-d tree that can grow.** Keep a `cKDTree` for the "old" nodes plus a short list of nodes added since it was
   last built. Answer a query with the better of the k-d tree's answer and a brute-force pass over the short list,
   and rebuild when the list reaches B nodes. Verify it returns the same index as brute force on 1,000 random
   queries, then find the B that is fastest at 10,000 and at 100,000 nodes. (Hint: think about √n.)

3. **When coordinates lie.** A continuous joint at +3.1 rad is 0.08 rad from one at −3.1 rad. Build a k-d tree on
   raw angles for the points `[-3.1]` and `[2.0]` and query `[3.1]`: which point does it return, and which is
   really closer? Explain why a GNAT, which only calls `distance(a, b)`, gets this right if you give it a
   wrap-around distance, and why a *plain* k-d tree cannot. Then build it with `boxsize=2 * np.pi` on the angles
   taken modulo 2π: what changes?

---

**Previous:** [A2 Seidel and Linear Programming](A2_seidel_and_linear_programming.md) · **Next:** [A4 From This Course to MoveIt 2](A4_moveit_bridge.md)
