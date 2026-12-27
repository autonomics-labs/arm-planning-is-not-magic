# Constrained and Cartesian Motion (optional)

> "Move the tool in a straight line" and "don't tip the cup" are the two most common requests to a real arm planner.
> Neither is a goal configuration, so nothing in chapters 05–09 can answer them as they stand.

**This chapter is optional.** The course's main path ends with [chapter 12](12_production_robot.md); this one
builds on chapters 03, 05 and 06 for readers who want the next step. It shows the two standard answers:
- **IK at every step along a line**, which is what MoveIt's `computeCartesianPath` does;
- **planning on a constraint surface**, with OMPL's projection and atlas state spaces.

It also shows how each one fails on our UR5. Most of it runs without OMPL; planning on the surface needs it
(`pip install ompl`).

## At a glance

- **Explain** why a constraint such as "keep the cup upright" defeats plain sampling, and why a plan that ignores it
  tips the cup by more than 100°.
- **Predict** where a straight tool line solved by IK will fail: joints racing near a singularity, no IK solution, or
  a collision. Read the fraction achieved the way MoveIt reports it.
- **Write** a shortcut that keeps a constrained path on its constraint, and see why chapter 06's doesn't.
- **Time:** ~30 min reading + ~10 min demo + ~20 min exercise. **Prerequisites:** [03](03_ik_vs_planning.md),
  [05](05_sampling_based_planning.md), [06](06_path_smoothing.md).

[Watch the 42-second clip](https://autonomics-labs.github.io/arm-planning-videos/#11-constrained-motion): *Constrained motion: keep the cup upright (optional)*, narrated, with captions.

---

## 1. Requests That Aren't Goals

Chapters 05–09 move the arm from one configuration to another and don't care what happens in between, as long as
nothing collides. Many real tasks care about the in-between:

- **a straight tool line:** insert a peg, run a weld or wipe a table. The tool's *path* is the task;
- **a held orientation:** carry a cup or a tray. Every state on the way must keep the tool level.

[Chapter 01](01_configuration_space.md) put it plainly: Cartesian planners "have to turn every pose into joint angles
with IK, and that is exactly where they fail". This chapter shows how they fail, and what the alternative is.

In this repo's UR5 the gripper approaches along the tool **x**-axis. In a side grasp, a held cup's axis is the tool
**z**-axis. So "keep the cup upright" means "keep the tool z-axis pointing straight down"
(`core.cartesian.TOOL_Z_DOWN`).

---

## 2. Straight Lines: IK Every Few Millimetres

`core.cartesian.cartesian_line` does what MoveIt's `computeCartesianPath` does:
1. place tool poses every 5 mm along the line, all with the same orientation;
2. solve each one with chapter 03's exact IK, and keep the branch closest to the previous configuration;
3. stop at the first pose that has no solution within the joint limits, would make a joint jump more than
   `max_joint_step` (0.05 rad) in one step, or is in collision.

Like MoveIt, it does not raise. It returns the **fraction** of the line it achieved, and why it stopped: `reason` is
`"ok"`, `"no IK"`, `"joint jump"` or `"collision"`, and `status` says the same in words, with the step. Knowing *why*
matters more than the fraction: each reason has a different fix. Demo 11 runs four lines, all with the tool pointing
straight down:

| Line | Result |
|---|---|
| A: 40 cm sideways in front of the robot | **100 %**: 81 poses, no joint moves more than 0.014 rad per 5 mm step |
| B: the same height, crossing behind the base axis | **100 %**, but only because angles are unwrapped: joint 5 passes π on the way (below) |
| C: low, through a box on the table | **46 %**: the pose at step 42 is in collision. A straight line has no room to go around anything |
| D: 50 cm straight out, toward the edge of reach | **77 %**: near full reach the elbow straightens, a singularity, and joint 3 would move 0.051 rad in one 5 mm step |

![Left: on a log scale, the largest joint step per 5 mm of tool motion along lines A and D. Line A stays flat near 0.01 rad. Line D climbs steadily as the tool moves outward and crosses the dotted 0.05 rad limit after about 0.39 m, where a dashed line marks where cartesian_line stops; beyond it the steps spike to about 3 rad. Right: the cup's tilt along a plain RRT-Connect path around a wall, rising from 0 to 138 degrees and back, far above the green band of the allowed 5 degrees.](figures/11_constrained_motion.png)

*What to notice: on the left, line D's joint steps grow faster and faster as the arm stretches out. Near full reach
the elbow straightens (q₃ → 0), a singularity: a little more tool motion takes ever more joint motion, then the arm
flips onto its other elbow branch (the spike). On the right, a plan that only avoids collisions tips the cup by 138°,
although its start and goal are both upright.*

**Between the solved poses**, the controller moves in joint space ([chapter 10](10_controllers_and_execution.md)).
That is not quite straight in the workspace. On line A, with poses 5 mm apart, the tool leaves the line by at most
0.009 mm. With poses 20 cm apart it would leave it by 13 mm (Break it 3).

**Line D is an honest failure.** "Try harder" doesn't help: past about 0.83 m the arm can't follow the line smoothly
with the tool pointing down. Stop short of the singularity, change the tool's orientation, or move the line.

**Line B works, but needs one detail.** Chapter 03's IK returns every angle in (−π, π], while most UR5 joints turn
±2π. On line B joint 5 passes π. Taken as returned, the nearest solution on the far side is about 2π away, or on a
different branch: a jump that isn't really there. So `cartesian_line` first shifts each solution by whole turns
toward the previous configuration ("unwrapping"). Without that, line B stops at 54 % with a fake "flip" (Break it 2).

---

## 3. A Constraint Is a Function That Should Be Zero

Write the requirement as a function **F(q)** of the joint angles that is zero exactly when it holds:

- **cup upright:** F(q) = the horizontal part (x, y) of the tool z-axis. That's **2** equations
  (`core.cartesian.upright`);
- **tray level at 30 cm:** the same two, plus (tool height − 0.30). That's **3** equations
  (`core.cartesian.upright_at_height`).

Each equation removes one dimension. The upright configurations form a 4-dimensional **surface** inside the
6-dimensional joint space; the tray configurations form a 3-dimensional one. Mathematicians call such a surface a
*manifold*.

A surface has no volume, so uniform sampling ([chapter 05](05_sampling_based_planning.md)) essentially never lands on
it. On the UR5, only **0.46 %** of uniform samples are even within 5° of upright, and none is exactly upright. Sample
and reject is hopeless, and a plain planner ignores the constraint altogether: that's the 138° on the right of the
figure.

---

## 4. Planning on the Surface: Projection and Atlas

OMPL keeps the planner, RRT-Connect here, and changes the **state space** it samples in (Kingston, Moll & Kavraki,
2019). `planners/constrained.py` wraps both of its methods:

- **Projection** takes an ordinary step and pulls the result back onto the surface. It uses Newton steps on F, guided
  by F's Jacobian, the same tool as chapter 02's velocity kinematics.
- **Atlas** builds small flat patches ("charts") that touch the surface, like a tiled map of a globe. It samples and
  steps on those patches, then projects onto the surface.

`delta` is the step along the surface between the states OMPL checks. On demo 11's problem (move the cup 60 cm past a
wall between start and goal, staying upright):

| Method | Result (one run each; times vary by machine) |
|---|---|
| plain RRT-Connect (scratch, seed 1) | a path, but the cup tips up to **138°** |
| OMPL projection, delta 0.05 | **no path in 30 s** |
| OMPL projection, delta 0.2 | no path in 30 s in our last run; about 20 s in another (it is that close to the limit) |
| OMPL atlas, delta 0.05 | **77 states in about 0.5 s**; the cup stays within **0.000°** of upright, collision-free |

The durable lesson isn't the seconds (they vary by machine and by run; the demo prints them): **projection needs a
larger step to make progress**, and the atlas doesn't. The atlas wins here because it remembers the surface's shape.
Projection rediscovers it at every step. Every state of
the returned path is on the surface, and the states are close (`delta`). The robot still moves between them in
straight joint-space lines, so `plan_constrained` re-checks every edge for collisions every 0.05 rad (chapter 04) before
returning the path.

---

## 5. Post-Processing Must Know the Constraint

Chapter 06's shortcut joins two states with a straight joint-space edge if that edge is **collision-free**. It never
asks about the constraint. On the curved 3-D tray surface, demo 11 measures:

- the atlas plan holds the tray's height to about **0.1 mm** (160–180 states, depending on the run);
- after chapter 06's shortcut (5 states), the tray is up to **22 mm** off its height.

The fix is the same shortcut with one more test: only accept an edge if every point along it still satisfies the
constraint. That is this chapter's exercise. The same goes for every step after planning: a spline or time
parameterization that rounds corners must stay on the surface, or be checked against it.

Sometimes a shortcut happens to stay on the constraint. The upright path survived it on this problem. Don't rely on
that: the exercise's checks include a straight joint-space edge that keeps the tool level but swings it 5 cm off its
straight line.

---

## 6. Takeaway

- A straight tool line is a chain of IK problems. It fails near singularities (the joints race), where IK runs out,
  and at obstacles; the honest answer is a **fraction achieved**, not an exception. Unwrap the angles, or a joint
  passing π looks like a failure too.
- A constraint F(q) = 0 turns joint space into a thin surface. Sampling can't find it by chance: plan *on* it with a
  constrained state space (atlas or projection), or the plan will break the constraint.
- Everything after planning (shortcuts, splines, timing) must respect the constraint too, or it silently breaks what
  the planner guaranteed.

---

## Run it

```bash
python demos/11_constrained_motion.py                # four straight lines, the upright cup, the tray (about 10 s)
python demos/11_constrained_motion.py --projection   # also OMPL's projection space (slow: about a minute)
```

In your own code:

```python
from core.cartesian import cartesian_line, upright
from planners.constrained import plan_constrained   # needs OMPL

line = cartesian_line(robot, start_xyz, end_xyz, q_seed)          # line.path, .fraction, .reason, .status
path, seconds = plan_constrained(space, upright(robot), 2, q_start, q_goal, method="atlas")
```

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/11_constrained_motion.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/11_constrained_motion.ipynb) *(the first visit downloads about 55 MB)*
The companion notebook, [11_constrained_motion.ipynb](../notebooks/11_constrained_motion.ipynb), walks through the demo one plot at a
time: the four lines, the tilt of the cup, the atlas plan and what the shortcut does to it. Its OMPL cells skip themselves
where OMPL is not installed (the browser). The demo prints every number quoted here.

> [!TIP]
> **Break it.** Change one setting, predict, then run.
>
> 1. **Change:** call `cartesian_line` on line D with `max_joint_step=4.0`, so the jump limit never stops it.
>    **Predict:** how far does it get now, and is the motion fine? **Then run:** measure how far the tool leaves the
>    line *between* the poses (interpolate in joint space and run FK). **You should see** 89 % and `no IK` at the end,
>    while the tool swings up to **743 mm** off the line as the elbow flips through straight.
> 2. **Change:** in `core/cartesian.py`, replace the unwrapped solutions with the raw ones
>    (`ik.inverse_kinematics(...)` straight into the limit filter). **Predict:** does line B still complete? **You
>    should see** it stop at 54 %, at step 66, with joint 6 "jumping" 3.14 rad: the nearest *returned* solution is on
>    another branch, because joint 5 can't continue past π. Put the unwrapping back.
> 3. **Change:** solve line A every 20 cm instead of every 5 mm (`step=0.20, max_joint_step=1.0`). **Predict:** how
>    far does the tool leave the line between the 3 poses? **You should see** up to **13.4 mm** (0.9 mm at 5 cm,
>    0.009 mm at 5 mm). The poses are exact; the motion between them isn't.
> 4. **Change:** run `python demos/11_constrained_motion.py --projection`. **Predict:** projection or atlas, which is
>    faster on the upright cup? **You should see** the atlas plan in under a second, and projection find nothing in
>    30 s at delta 0.05.

## Check yourself

Complete [`exercises/ch11_constrained_motion.py`](../exercises/ch11_constrained_motion.py) (`edge_on_manifold()`
and `shortcut_on_manifold()`), then run:

```bash
python -m exercises check 11
```

The checks use a flat constraint, a curved one, and a real UR5 straight-line path. None of them needs OMPL.

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Why can't RRT just sample upright configurations?</strong></summary>

**Because they have no volume.** "Upright" is 2 equations, so the upright configurations form a 4-D surface in 6-D
joint space, and a uniform sample lands exactly on it with probability zero. Even "within 5°" is only about 0.5 % of
samples. You have to construct points on the surface (by projection or an atlas) rather than wait for them.

</details>

<details>
<summary><strong>cartesian_line reports 100 % on a line. Is the tool guaranteed to stay on it?</strong></summary>

**Only at the solved poses.** Between them the controller interpolates in joint space, and the tool cuts a small
curve. That's 0.009 mm at 5 mm steps here, but 13 mm at 20 cm steps. With the jump limit off, line D's elbow flip
swings the tool 743 mm off the line between two poses. The step size and the jump limit are what make the fraction
mean something.

</details>

<details>
<summary><strong>Line A's two ends differ only in joints 1 and 5. Does the straight joint-space move between them keep the tray level?</strong></summary>

**Yes, and it still isn't a straight line.** Turning the base and the wrist by the same angle swings the tool around
the base at a fixed height, upright. So the tray constraint holds exactly, but the tool follows an arc about 5 cm off
the straight line. Which constraint you check decides whether a shortcut is allowed.

</details>

## Exercises

1. **Shortcut on the surface.** Implement `edge_on_manifold()` and `shortcut_on_manifold()` (see **Check yourself**).
   Then apply yours to demo 11's tray path: how many states remain, and what is the largest height error now?
2. **Closer to the edge.** Line D stops at 77 % with the default `max_joint_step` (0.05 rad). Try 0.1 and 0.2: how
   much further does it get, which joint stops it each time, and how far does the tool stray between poses? Where
   would you set the limit for a real robot, and why not higher?
3. **Tighter or looser.** Re-run the atlas plan for the upright cup with `delta` = 0.02, 0.05 and 0.2. How do the
   planning time and the number of states change? What does `delta` trade?

## Further reading

- Kingston, Moll & Kavraki, *Exploring Implicit Spaces for Constrained Sampling-Based Planning* (IJRR 38(10–11),
  2019): the projection, atlas and tangent-bundle state spaces OMPL implements.
- OMPL, [Constrained planning](https://ompl.kavrakilab.org/constrainedPlanning.html): the same ideas with OMPL's own
  examples.
- MoveIt 2, [`computeCartesianPath`](https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html)
  (straight lines, the fraction achieved) and
  [OMPL constrained planning](https://moveit.picknik.ai/main/doc/how_to_guides/using_ompl_constrained_planning/ompl_constrained_planning.html).
- Tedrake, *Robotic Manipulation*, [chapter 6](https://manipulation.mit.edu/trajectories.html): the optimization
  view of the same problems.

---

**Previous:** [10 Controllers and execution](10_controllers_and_execution.md) · **Next:** [Capstone: pick a cup off a shelf](capstone.md)
