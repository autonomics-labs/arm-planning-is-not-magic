# Why Production Planners Are So Much Faster

> Our RRT-Connect plans in milliseconds. Production planners plan in microseconds. The gap is not a cleverer
> algorithm: it is how many collision checks per second the machine can ask, and what the checker is allowed to get wrong.

## At a glance

- **Explain** why checking one configuration per NumPy call is *slower* than the course's scalar checker, and why a
  batch of 1000 is about 7 times faster.
- **Measure** where the speed-up comes from (call overhead, then the broadphase) and where it does not (a whole
  RRT-Connect run gains little).
- **Check** a whole edge in two batches so a blocked edge still stops early.
- **Judge** the trade production planners make: a thinner robot model is faster and sometimes wrong, and a planner
  finds the places where it is wrong.
- **Time:** ~35 min reading + ~15 min experiments. **Prerequisites:** [04 Collision Checking](04_collision_checking.md)
  (capsules, broadphase), [05 Sampling-Based Planning](05_sampling_based_planning.md) (RRT-Connect and its edge
  checks), [12 Production Robot](12_production_robot.md). This chapter is advanced and optional: the main path ends
  with chapter 12. No C++ and no new package.

> Timings in this chapter were measured on an Apple M3 Pro in December 2026, with demo 00's UR5 and scene. Your
> numbers will differ; the shapes will not. Counts and percentages (agreement, valid paths) are seeded, but floating
> point differs a little between machines and Python versions, so a valid-path count can move by a path or two
> (a Linux run printed 57 and 96 where the tables below say 58 and 97). The lesson (about 32 against about 60
> against about 97) does not move. Every number comes from `python demos/15_production_speed.py`.

[Watch the 43-second clip](https://autonomics-labs.github.io/arm-planning-videos/#15-production-speed): *Fast, because the model is thin*, narrated, with captions.

---

## 1. Where we start

Every planner in the course asks one question over and over: *is this configuration free?* Chapter 04's answer
costs about **33 µs** per configuration on demo 00's scene. A whole RRT-Connect run on that scene takes a few
milliseconds because it asks that question a few hundred times.

A production planner asks it millions of times a second. Reducing the cost of the question is most of the game.
The rest of this chapter takes the course's checker apart and rebuilds it for volume.

---

## 2. Batching: one call for many configurations

The obvious idea is "vectorize it": hand NumPy all the configurations at once. `ShapeCollisionManager.in_collision_batch`
does that. It takes an array of shape `(B, 6)` and returns `B` booleans, with exactly the same answer as calling
`in_collision` `B` times (the tests check 2000 random configurations and a whole line of them).

Its cost per configuration, against the scalar checker's 32.7 µs (these are the figure's numbers; a later run of the
demo prints slightly different ones, 32.6 µs against 57.1, 18.5, 6.3 and 4.6 µs):

| batch size B | µs per configuration | against scalar |
|---:|---:|---:|
| 1 | 53.5 | 0.6x (slower) |
| 10 | 17.0 | 1.9x |
| 100 | 6.0 | 5.4x |
| 1000 | 4.3 | 7.6x |

![Cost per configuration against batch size](figures/15_production_speed.png)

*What to notice:* the curve starts **above** the scalar line. A batch of one pays NumPy's per-call cost (a dozen
small array operations, each with its own overhead) and gets nothing back. Batching is **overhead amortization**:
the overhead is paid once for all `B`.

Half of the win is not the batching, it is the **broadphase**. Chapter 04's checker skips the exact capsule
distance when a capsule's bounding box does not touch the obstacle's. The batch version does the same on a
`(B, K)` array of boxes (`K` = 14 capsules) and runs the exact distance only on the survivors. Without it, every
capsule would get the exact test against every box and the batch would lose most of its advantage.

> **Honest limit:** the batch forward kinematics (`capsule_segments_batch`) is written for the **UR layout** only.
> For other chains (the SO-101, for instance) it falls back to a Python loop over `capsule_segments`, so it is
> correct everywhere and fast on UR arms.

---

## 3. Checking a whole edge

A planner does not check single configurations, it checks **edges**: samples along a segment at `edge_step`
= 0.1 rad. With batching, a free edge can be checked in one call. Measured on edges that nothing blocks, so early
exit cannot help:

| samples on the edge | one by one | batched | speed-up |
|---:|---:|---:|---:|
| 5 | 237 µs | 143 µs | 1.7x |
| 10 | 481 µs | 285 µs | 1.7x |
| 25 | 1407 µs | 375 µs | 3.8x |
| 50 | 3407 µs | 489 µs | 7.0x |

Longer edges gain more, up to the 7x of a large batch. But most edges a planner proposes are **blocked**, and the
scalar checker stops at the first colliding sample (it tries the end and the middle first, chapter 05). A batch
that always checks every sample wastes that.

The compromise, in `scratch.py`'s `_edge_free_batched`: check the **end sample and the first few in bisection
order** (a chunk of 4) as one batch, and only if they are free check the rest as a second batch. A blocked edge
costs at most 4 checks, a free edge costs two calls. It is opt-in (`state_space.batch_edges = True`) so every other
chapter keeps its exact check counts, and the paths are identical either way (tests: RRT, RRT-Connect, PRM and RRT*).

### What it buys a whole plan

RRT-Connect on demo 00, median of 20 seeds: **5.4 ms with batched edges, 11.2 ms with scalar ones**, identical paths. In
an earlier run on the same machine the two numbers were 5.8 and 7.7 ms: the gap moves with machine load, and it is smaller than the 7x
of section 2. Reason: most edges a planner proposes are blocked, so it stops after
one or two checks and rarely has a large batch to hand over. **Batching alone makes the check fast, it does not make the planner fast.**

---

## 4. A thinner robot

The other half of production speed is changing the *model*. Chapter 04's capsule (a segment with a radius) needs a
segment-to-obstacle distance. A **sphere decomposition** replaces each capsule by `k` equal spheres of the
capsule's radius along its axis, and a sphere against an obstacle is a point-to-obstacle distance: no segment
algebra, fixed-size arithmetic, the same instructions for every sphere. That is what SIMD hardware likes.

The spheres lie **inside** the capsule (the first sits half a step from its end), so the model is **optimistic**: it
can miss a collision (call a colliding configuration free) but never invents one. Over 5000 random configurations
on demo 00's scene (the capsule checker is the reference):

| spheres per capsule | µs per configuration | agrees with capsules | collisions called free | free called colliding |
|---:|---:|---:|---:|---:|
| 1 | 2.6 | 92.6% | 368 | 0 |
| 2 | 8.4 | 97.7% | 114 | 0 |
| 4 | 24.0 | 97.7% | 113 | 0 |
| 6 | 45.9 | 99.2% | 39 | 0 |

(The zero in the last column is a theorem, and the tests check it for k = 1, 2, 4 and 8: spheres inside the
capsule cannot touch anything the capsule misses.)

Notice what the **NumPy** times say: more spheres cost *more*, and only one sphere per capsule beats the capsule
batch (4.6 µs in this run). In NumPy the sphere model does more array work than the capsule one. The sphere model's
speed in production comes from what NumPy cannot give: a compiled planner loop, SIMD lanes checking 8 spheres per
instruction, no interpreter. The tables show the *trade*, not the production speed.

---

## 5. The trade-off: 93% agreement is not 93% of paths

If a model agrees with the true one on 92.6% of random configurations, surely it plans nearly right? No.

A planner **searches for free space**. It will keep sampling until it finds a path, and every spot where the
model is optimistic is a gap it can squeeze through. So the paths it picks are biased toward exactly the places
where the model is wrong. Plan with the thin model, then re-check each path with the capsule model every 0.02 rad
(seeds 1–100, RRT-Connect, demo 00):

| planned with | solved | valid under the capsule checker |
|---|---:|---:|
| 1 sphere per capsule | 100 | 32 |
| 2 spheres per capsule | 100 | 58 |
| 4 spheres per capsule | 100 | 60 |
| capsules | 100 | 97 |

All four models "solve" all 100 problems. With one sphere per capsule only 32 of the paths are valid. Even four
spheres, which agree with capsules on 97.7% of random configurations, give 60. The capsule planner's own few
failures (three on the author's machine) are chapter 04's discretization lesson in action: it checked at 0.1 rad and we re-check at 0.02.

Production planners deal with this by **inflating** the spheres, by planning with a safety margin and by
re-validating the final path with an exact model. It is a choice about where to be wrong, and it is made on
purpose.

---

## 6. What production adds that NumPy cannot

- **A compiled loop.** The planner, the sampler and the checker live in one C++ function. No interpreter, no
  per-call overhead, no Python objects.
- **SIMD.** Several spheres or configurations per instruction, because every one runs the same fixed-size code.
- **A model made for the machine.** Spheres, fixed sizes, no branches.
- **Everything at once.** Section 3's batching matters less when the whole planner is fast.

Libraries in this space include [VAMP](https://github.com/KavrakiLab/vamp) (SIMD sphere checking and planning, in
the further reading), FCL and Bullet (general collision libraries), and MoveIt's own checker. We did not run
VAMP for this chapter and we quote no VAMP numbers.

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/15_production_speed.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/15_production_speed.ipynb) *(the first visit downloads about 55 MB)*

The notebook walks through the demo's functions step by step, with small plots and one cell to change and predict. It runs
in the browser beta too; the timings it prints depend on your machine, and the browser is slower than a laptop.

```bash
python demos/15_production_speed.py           # every number above, about 10 seconds
python demos/15_production_speed.py --quick   # fewer configurations and seeds, a few seconds
```

The demo needs no viewer. It prints the batch curve, the edge table, the RRT-Connect comparison, the sphere table
and the path-validity table.

> [!TIP]
> **Break it: trust a thin model.** Save this as `try_spheres.py` in the repo root and run `python try_spheres.py`
> (a few seconds). The sphere model never reports a collision the capsules deny, so ask how many it misses:
>
> ```python
> import importlib
> import numpy as np
> from core.robot_model import UR5RobotModel
> from core.sphere_model import sphere_in_collision_batch
>
> KS = (1, 2, 4)                                   # Break it: change this
> demo00 = importlib.import_module("demos.00_start_here")
> robot = UR5RobotModel()
> manager = demo00.SCENE.apply_collision(robot)
> Q = np.random.default_rng(0).uniform(-np.pi, np.pi, (2000, 6))
> truth = manager.in_collision_batch(Q)
> for k in KS:
>     spheres = sphere_in_collision_batch(manager, Q, k)
>     print(f"k={k}: {(truth & ~spheres).sum()} of {truth.sum()} colliding configurations called free, "
>           f"{(~truth & spheres).sum()} free ones called colliding")
> ```
>
> As written it prints, for k = 1, 2 and 4, about 151, 53 and 55 of 1576 colliding configurations called free and
> 0 free ones called colliding (exact counts can move by one or two between machines).
>
> 1. **Change:** `KS = (8, 16)`. **Predict:** do enough spheres catch every collision? **Then run:** the script.
>    **You should see:** about 12 and 4 missed. More spheres fill the gaps, but even 16 per capsule still miss a few,
>    and each one costs more (section 4).
> 2. **Change:** `KS = (3, 5, 6)`. **Predict:** does the miss count fall steadily with k? **Then run:** the script.
>    **You should see:** about 50, 27 and 17 missed. The count falls with k but unevenly (k = 2 and k = 4 above are
>    almost equal), because where the spheres sit decides which gaps they leave. The 'called colliding' count stays 0.

## Check yourself

```bash
python -m exercises check 15      # write a batched capsule-vs-sphere test and a two-chunk edge check
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Why is a batch of one slower than the scalar checker?</strong></summary>

**Because NumPy charges per call, not per configuration.** The batch checker runs a dozen array operations; each has
a fixed cost that a single configuration cannot spread out. The scalar checker has a lower fixed cost because it
does less per call. The batch wins only after about ten configurations.

</details>

<details>
<summary><strong>A batch is 7 times faster per check, but RRT-Connect gets only about 1.3 to 2 times faster. Why?</strong></summary>

**Because most edges are blocked early.** A blocked edge ends after one or two checks, so the planner rarely has a
large batch to give. The speed-up on a whole plan is bounded by how much of the plan's time
is spent in big batches.

</details>

<details>
<summary><strong>The sphere model agrees with capsules on 97.7% of configurations at k = 4. Why do only 60 of 100 planned paths survive a capsule re-check?</strong></summary>

**Because the planner looks for the 2.3%.** The model never invents a collision, so every disagreement is a
configuration that is wrongly free, and a planner that searches for free space finds those first. Agreement on
random samples says little about agreement on what a planner chooses.

</details>

## Exercises

1. **Batch the sphere test.** `python -m exercises check 15` has two functions to write. The first is chapter 04's
   capsule-against-sphere test for `B` configurations with no Python loop. Check the `B = 1` case too.
2. **Chunk an edge.** The second is an edge check with two batch calls: the end sample and the first bisection
   samples, then the rest. Which edges cost one call and which two?
3. **Find the break-even.** Measure `in_collision_batch` for `B = 1 … 20`. Where does it cross the scalar line on
   your machine, and what does that depend on?
4. **A margin.** Add a margin to each sphere (radius + 5 mm) in `sphere_in_collision_batch`. How many extra
   configurations does it call colliding at k = 1, and how many paths in the validity table survive?

## Further reading

- W. Thomason, Z. Kingston and L. E. Kavraki, "Motions in Microseconds via Vectorized Sampling-Based Planning",
  ICRA 2024 (VAMP: planning with SIMD collision checking).
- C. Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005, chapters 4–5 (bounding volumes, closest points
  of segments).
- I. Şucan, M. Moll and L. Kavraki, "The Open Motion Planning Library", IEEE Robotics & Automation Magazine 19(4),
  2012.
- J. Pan, S. Chitta and D. Manocha, "FCL: A general purpose library for collision and proximity queries", ICRA 2012.

---

**Previous:** [14 Optimization-based planning beyond CHOMP](14_optimization_planning.md) · **Next:** this is the last advanced chapter; go back to the [capstone](capstone.md)
