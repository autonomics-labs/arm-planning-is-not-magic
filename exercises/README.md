# Exercises: write the function, get instant feedback

Every chapter from 01 to 10, the optional chapter 11, the advanced chapters 13 and 15 and appendix A1 have one small file to edit. Each function you write is a real piece of a motion
planner, and the checks tell you right away whether it works.

| Chapter | Your file | You write |
|---|---|---|
| 01 Configuration space | `ch01_configuration_space.py` | `arm_hits_circle`: does ANY link of a 2-link arm touch an obstacle? |
| 02 Forward kinematics | `ch02_forward_kinematics.py` | `geometric_jacobian`: how each joint moves the end effector |
| 03 IK vs planning | `ch03_ik_vs_planning.py` | `select_ik_solution`: pick the closest valid, collision-free IK branch |
| 04 Collision checking | `ch04_collision_checking.py` | `capsule_sphere_clearance`: the gap between a link capsule and a sphere |
| 05 Sampling-based planning | `ch05_sampling_based_planning.py` | `nearest` and `steer`, the two halves of every RRT step |
| 06 Path smoothing | `ch06_path_smoothing.py` | `shortcut`: greedy shortcutting of a zig-zag path |
| 07 Path vs trajectory | `ch07_path_vs_trajectory.py` | `rest_to_rest_duration`: the bang-coast-bang time TOPP-RA computes |
| 08 TOPP-RA | `ch08_toppra.py` | `slowest_speed_on_circle`: how curvature caps speed (checked against TOPP-RA) |
| 09 Ruckig vs TOPP-RA | `ch09_ruckig_vs_toppra.py` | `jerk_limited_ramp_time`: what a jerk limit costs (checked against Ruckig) |
| 10 Controllers and execution | `ch10_controllers_and_execution.py` | `control_torque` (PD + feedforward) and `delay_error` (what command latency costs) |
| 11 Constrained motion (optional) | `ch11_constrained_motion.py` | `edge_on_manifold` and `shortcut_on_manifold` (shortcuts that keep a constraint) |
| 13 Informed RRT* (advanced, optional) | `ch13_informed_rrt_star.py` | `informed_sample`: a uniform point in the ellipsoid that can hold a shorter path (then it plans demo 00) |
| 14 Optimization-based planning (advanced, optional) | `ch14_optimization_planning.py` | `stomp_update`: STOMP's probability-weighted noise at every waypoint (then it plans demo 00) |
| A1 Trajectory optimisation (optional) | `a1_trajectory_optimization.py` | `obstacle_cost`: CHOMP's clearance cost and its slope (then it plans demo 00) |
| 15 Production speed (advanced) | `ch15_production_speed.py` | `capsules_hit_sphere_batch` (ch04's capsule-sphere test for B configurations at once) and `edge_free_chunked` (an edge in two batch calls, so a blocked one still stops early) |

## How it works

1. Open the file and replace `raise NotImplementedError(...)` with your code. The docstring has hints.
2. From the repo root, run:

   ```bash
   python -m exercises check 05     # one chapter (or: pytest exercises/checks/test_ch05.py)
   python -m exercises check all    # everything
   ```

3. A failing check prints what went wrong and a hint. Untouched exercises show as *waiting*, not as errors.
4. To see where you are, `python -m exercises progress` lists every chapter as done, half done, failing or not
   started, scores your challenge entries against par, and suggests the next chapter. It reads your files each time
   (a few seconds) and stores nothing.

Reference solutions are in [`solutions/`](solutions). Try first: a failing check teaches more than a finished answer.

## Challenges: beat par

`my_challenges.py` holds a planner and two timing entries. They work, but they're naive. Improve them and run:

```bash
python -m exercises challenge          # the scoreboard
python -m exercises challenge --json   # the same result as JSON, to paste into a Discussion
```

```text
challenge            score (lower wins)          you        par
----------------------------------------------------------------
fewest-checks        collision checks           6320        418
shortest-path        path length [rad]         12.10       9.48
fastest-trajectory   duration [s]               5.90       2.25
gentlest-trajectory  peak accel [rad/s^2]       2.00       1.12
```

**Par** is one reference entry (`exercises/solutions/my_challenges.py`), scored the same way. Its planner is the
from-scratch RRT-Connect with its default settings (seed 1, a 2.5 rad step, at most 5,000 iterations, edges checked every
0.1 rad), followed by 10 shortcut passes. Its timing is TOPP-RA's default smooth mode. Par is what those settings give,
not the best a planner can do: changing the step, the edge order or the shortcut budget moves both numbers.

- **fewest-checks / shortest-path:** plan the UR5 around three obstacles. Every call into the course's collision
  checker during your entry counts as one check, whatever route it takes (`state_space.is_valid()`,
  `robot.in_collision()`, or a checker you build yourself). Every edge you return is re-verified every 0.02 rad, so a
  path that clips an obstacle is disqualified. Fewer checks and a shorter path pull against each other. Can you win
  both?
- **fastest-trajectory:** time a 12-waypoint path within velocity and acceleration limits, staying within 0.01 rad of
  it. The starter stops at every waypoint. Can you get under par?
- **gentlest-trajectory:** follow the same path under the same limits and arrive by 3.0 s. Minimise the largest
  absolute joint acceleration over the whole motion. The starter finishes early. Stretching every time stamp by
  a factor of `k` divides accelerations by `k²`. Can you do better by changing where you slow down?

**How a score is made:**
- Your entries run on **3 scene variants** (seeds 1, 2, 3). Each variant moves the goal and nudges the obstacles, and
  the timing path changes with it. The score is the **median**; an entry that fails any variant is disqualified.
- `--scene-seed 0` runs only the public demo 00 scene, for practice, and `--scene-seed` takes any other seeds too
  (`--scene-seed 17 42 91`). Try new ones as well as 1, 2 and 3: an entry tuned to the seeds it practised on may
  not hold up on others.
- Scores measure collision checks, path length (rad), trajectory time (s) and peak joint acceleration (rad/s²).
  Your computer's speed does not affect them.
- Your paths and trajectories are re-checked outside your code, but your check count can only be measured while it
  runs. So an entry that does more with the collision checker or the scorer than call `robot.in_collision()` or
  `state_space.is_valid()` has no fair fewest-checks score, and only its code shows that (#94).
- NumPy's global random generator and Python's `random` are seeded before each run. Use them, or seed your own, and
  you get the same score every time. `shortcut_smoothing` and `smooth_path` draw from that global generator too,
  unless you give them one of their own (`rng=np.random.default_rng(0)`, or just `rng=0`).
- On Linux, scores are bit-for-bit the same on every machine. On macOS, the BLAS library rounds a few last bits
  differently, so a planning entry can differ by a few checks (the starter: 6316 vs 6320). The `--json` result
  records the system it ran on.

**Share your results:** run `python -m exercises challenge --json` and post the result, with your approach (and your
`my_challenges.py`, if you like), in the
[Show and tell](https://github.com/autonomics-labs/arm-planning-is-not-magic/discussions/categories/show-and-tell)
Discussions category. Its `entry_sha256` names the file you scored. Posted results are your own runs: nobody re-scores or ranks them.

"Par" is the repo's own reference entry (`solutions/my_challenges.py`). The rules live in
[`challenges.py`](challenges.py).

## Capstone (optional): pick a cup off a shelf

After chapter 10, `my_capstone.py` chains every chapter into one task: pick a cup off a shelf and put it on a side
table. You write three helpers (the held cup as a collision object, straight-line moves by IK, and choosing an IK
branch for the grasp), each with its own checks, then chain them into `pick_and_place`. The referee times your motion,
runs it through chapter 10's controller and checks what the arm *actually* does. It is scored like the challenges
(median of 3 scene variants, same JSON). Par spills the cup: keep it upright and you earn the no-spill badge.

```bash
python -m exercises capstone                  # your helpers' checks, then the scoreboard
python -m exercises capstone --scene-seed 0   # practise on the public scene only
```

The task, the rules and hints for each stage: [`docs/capstone.md`](../docs/capstone.md). The referee:
[`capstone.py`](capstone.py).
