# Capstone (optional): Pick a Cup Off a Shelf

> Each chapter taught one stage on its own. A real task chains all of them, and the stages fight: a goal IK can
> reach but the arm can't approach, a plan that is valid until the arm carries something, a smooth path that the
> controller tracks a little off.

**This page is optional.** The course is complete without it. It is a 2–3 hour project for after
[Chapter 10](10_controllers_and_execution.md), scored automatically like the [challenges](../exercises/README.md).

## At a glance

- **Chain** IK goal selection, collision checking with an attached object, planning, smoothing, timing and
  tracking into one pick-and-place task.
- **Find** where the stages conflict, from the referee's messages: which rule broke, and where.
- **Beat par** on trajectory duration and collision checks, and earn the **no-spill** badge: the reference
  solution spills the cup.
- **Time:** 2–3 h. **Prerequisites:** chapters [03](03_ik_vs_planning.md) to [06](06_path_smoothing.md),
  [08](08_toppra.md) and [10](10_controllers_and_execution.md), and their exercises.

[Watch the 44-second clip](https://autonomics-labs.github.io/arm-planning-videos/#capstone-pick-and-place): *Pick, carry, place (optional)*, narrated, with captions.

---

## 1. The Task

The UR5 starts at HOME. A cup stands on a shelf in front of it. Move the cup to a side table on the robot's left.

| Part | Details |
|---|---|
| Shelf | back panel, two sides and two boards, open towards the robot. The opening is 34 cm high and 38 cm wide; the middle board's top is at z = 0.31 m. |
| Cup | an upright cylinder, radius 3.5 cm, height 12 cm, standing 5 mm above the board (no contact to model) |
| Side table | top at z = 0.20 m, centred at (0, 0.62) m |
| Grasp | around the cup's middle. The gripper points along the tool's **x** axis, and the cup's axis is the tool's **z** axis, up. |

The motion has seven segments, in this order:

1. **home → pre-grasp**: free space, gripper empty;
2. **approach**: 12 cm straight into the shelf along +x; *the gripper closes*;
3. **lift**: 2 cm straight up, holding the cup;
4. **retreat**: 12 cm straight back out of the shelf;
5. **transfer**: free space to above the table, holding the cup;
6. **place**: 12 cm straight in along +y; *the gripper opens*;
7. **withdraw**: back out, gripper empty.

## 2. What You Write

Everything is in [`exercises/my_capstone.py`](../exercises/my_capstone.py):

| Function | Chapter | What it does |
|---|---|---|
| `cup_collides(scene, q)` | 04 | Once the gripper closes, the cup is part of the robot: model it as a capsule on the tool's z axis and check it against every obstacle. |
| `straight_line(scene, q_from, p_from, p_to, R, holding)` | 03 + 04 | Exact IK every 5 mm along a straight tool path, staying on one IK branch, every step checked. |
| `choose_grasp(scene, p, R, approach_dir)` | 03 | Try all 8 IK branches for the grasp; keep the ones with a clear straight approach; take the best. |
| `plan_free(scene, q_a, q_b, holding, seed)` | 05 + 06 | **Given:** RRT-Connect, shortcutting and smoothing, with the cup when it is held. |
| `pick_and_place(scene)` | all | Chain them into the seven segments: `[(name, joint_path, holding), ...]`. |

Then run, from the repo root:

```bash
python -m exercises capstone                  # checks your three helpers, then scores your entry against par
python -m exercises capstone --scene-seed 0   # practise on the public scene only (faster)
python -m exercises capstone --json           # the result, to paste into a Discussion
```

The helpers have their own checks, with hints, like every chapter's exercises. Write them first.

## 3. The Referee

The referee ([`exercises/capstone.py`](../exercises/capstone.py))
trusts nothing your entry says about itself. It **rejects** an entry when:

- it doesn't start at HOME, or its segments don't join up;
- the gripper isn't within 1 mm and 1° of the cup when it closes, or of the place pose when it opens;
- the cup is dropped in mid-air: a segment without the cup between two with it;
- any edge, sampled every 0.01 rad, is in collision or outside the joint limits, **the cup included** while it is held;
- the arm passes through the cup: standing on the shelf before the grasp, held, or standing on the table after the
  release, the cup must stay clear of the arm's links up to wrist 2 (only the gripper may reach into it);
- the **tracked** motion collides. Each segment is timed with TOPP-RA (1 rad/s and 2 rad/s² per joint) and run
  through Chapter 10's controller (PD + feedforward, 10 % model error, 1 kHz), and the arm's *actual* motion is
  checked, not just the plan.

A valid entry is **scored** (lower wins) on trajectory duration, collision checks (every call into the course's
collision checker while your entry plans, however you reach it), the worst tracking error, and how far the held
cup leans. It runs on three scene variants (seeds 1, 2 and 3), each moving the cup along the board and its place
along the table. The score is the median, and an entry that fails any variant is invalid. Seed 0 is the public
scene this page describes.

**Par** is the reference entry, scored the same way:

| Score | Par (median of seeds 1–3) | On the public scene (seed 0) |
|---|---|---|
| Trajectory duration | 16.85 s | 11.0 s |
| Collision checks | 20,855 | 2,001 |
| Worst tracking error | 0.023° | 0.023° |
| Cup tilt | 174.9° | 105.8° |
| No-spill badge (≤ 10° on every variant) | no | no |

Par as CI scores it, on Linux. On macOS arm64 the checks can differ by a check or two (20,854 there), for the
reason given in [`exercises/challenges.py`](../exercises/challenges.py); the public-scene column was measured on
macOS.

## 4. Hints, Stage by Stage

- **Goal selection ([Chapter 03](03_ik_vs_planning.md)).** The grasp pose has 8 IK solutions, and on the public
  scene only 2 of them leave the arm clear of the shelf. A branch that is clear *at* the grasp can still fail on
  the way in, so test the whole straight approach. Your Chapter 03 exercise, `select_ik_solution`, is the first
  half of this.
- **The attached cup ([Chapter 04](04_collision_checking.md)).** After the gripper closes, every check must include
  the cup. At the grasp, lowering the tool 1.5 cm is fine for the empty arm, but with the cup held it pushes the
  cup 1 cm into the board. The capsule is the same shape as the robot's links in Chapter 04. `plan_free` already keeps
  the arm out of the cup; the reference's straight lines are short enough that only the gripper comes near it. Check
  yours with `cup_hits_arm(scene.robot, q, cup_axis(...))`.
- **Straight lines ([Chapter 03](03_ik_vs_planning.md)).** One joint-space move from pre-grasp to grasp does not
  keep the tool on a line; inside the shelf it has to. Solve IK at every step and take the solution closest to the
  previous one, or the arm flips branch halfway in.
- **Free space ([Chapters 05](05_sampling_based_planning.md) and [06](06_path_smoothing.md)).** `plan_free` is
  given. Its paths are valid, but they don't care how the cup is held.
- **Timing and tracking ([Chapters 08](08_toppra.md) and [10](10_controllers_and_execution.md)).** The referee
  times and tracks your path itself. A path that grazes an obstacle can be valid as planned and still collide as
  tracked.

## 5. Where the Stages Fight

The reference entry is valid, but it shows each conflict this page is about:

- **A goal IK can reach, but the arm can hardly get to.** On two of the three variants the cup stands 3–5 cm
  further right, and the branch that grasps it on the public scene hits the shelf's side. The only branch left
  reaches in with the shoulder turned almost half a turn, so both free-space moves get long: about 17 s and over
  20,000 checks, against 11 s and about 2,000 on the public scene.
- **The spilled cup.** Its free-space transfer turns the cup upside down (175°). Nothing in a joint-space planner
  knows that the tool's z axis should stay vertical.
- **Straight in joint space is not straight in space.** Replace the transfer with one straight joint move, and
  the referee rejects it: on the way, the arm sweeps through the shelf.

## 6. Beating Par

Some directions, in no particular order:

- Look at where par spends its checks: on the variants, almost all of them go to the two free-space moves. A
  cheaper planner set-up, or a different branch for the *place*, changes that; distance from HOME is only one way
  to choose.
- Keep the cup upright on purpose: the transfer can be a straight line in *Cartesian* space, with the tool's z
  axis vertical and only its yaw turning from the pick orientation to the place orientation. That is
  `straight_line` with a rotation that changes along the way. Or use
  [chapter 11](11_constrained_motion.md)'s planner, which keeps a constraint along a whole path:
  `plan_constrained(scene.space, upright(scene.robot), 2, q_a, q_b, is_valid=...)` plans the transfer with the
  tool's z axis vertical (`upright` from `core.cartesian`, `plan_constrained` from `planners.constrained`), and your
  cup check goes in `is_valid`.
- The withdraw retraces the place approach. Does it need its own IK?
- Fewer collision checks: test cheap conditions first, and don't recheck what you already know.

An entry built from those ideas scored 12.95 s and 9,788 checks (median), with the cup at 0.0° on every variant.
So the badge is reachable with the course's own tools. Keeping a constraint all along a path is
[chapter 11](11_constrained_motion.md)'s topic: *constrained motion planning*.

## 7. What Is Not Modelled

- No grasp physics: the gripper "closes" by a flag, and the cup stands 5 mm off the board, so nothing touches.
- No perception: the cup's pose is given.
- No gripper geometry beyond the UR5's own capsules, and no mobile base or second arm.

---

**Previous:** [11 Constrained and Cartesian motion](11_constrained_motion.md) · **Next:** the appendices,
starting with [A1 Trajectory optimization: CHOMP on the UR5](A1_ceres_and_trajectory_optimization.md). Or go back to the
[course map](../README.md#course-map).
