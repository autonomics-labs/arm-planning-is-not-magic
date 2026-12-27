# Path vs Trajectory (Where Time Finally Enters)

> A robot does **not** execute a path.
> It executes a **trajectory**.

## At a glance

- You will **explain** the difference between a geometric path q(s) and a timed trajectory q(t), and why planners only produce the first.
- You will **compute** the fastest rest-to-rest motion along a straight line under velocity and acceleration limits.
- You will **predict** why doubling the speed limit does not halve the execution time, and why waypoints must not be used as stops.
- **Time:** ~20 min reading + ~15 min demos and exercises. **Prerequisites:** [06 Path Smoothing](06_path_smoothing.md).

[Watch the 27-second clip](https://autonomics-labs.github.io/arm-planning-videos/#07-path-vs-trajectory): *Do more waypoints make the robot slower?*, narrated, with captions.

---

## 1. What a Planner Actually Outputs

Sampling-based planners (RRT, PRM, etc., chapter 05), even after smoothing (chapter 06), output:

* A sequence of configurations
* Connected by straight-line segments in C-space

Formally, this is a **path**:

```math
q(s), \quad s \in [0, 1]
```

Where:

* $`s`$ is a *path parameter*
* $`s`$ is **not time**

> This distinction is everything.

---

## 2. Definition: Geometric Path

A **path** is:

* A curve in configuration space
* Collision-free (for a planner's output: that is what makes it a *valid* path), as far as the checks can tell:
  every edge is checked at points a fixed step apart, and a thin obstacle between two of them is never seen
  ([chapter 04, section 8](04_collision_checking.md#8-resolution-interpolation-and-lies))
* Independent of time

Properties:

* Has length
* Has curvature
* Has no velocity
* Has no acceleration

Visual intuition:

```
q2 ↑
   |        ______
   |   ____/      \
   |__/             \
   |__________________→ q1
        s ∈ [0,1]
```

The planner’s job ends here.

---

## 3. Definition: Trajectory

A **trajectory** is:

```math
q(t), \quad t \in [0, T]
```

Where:

* Time is explicit
* Motion constraints apply

A trajectory must satisfy:

* Velocity limits: $`|\dot{q}| \le \dot{q}_{max}`$
* Acceleration limits: $`|\ddot{q}| \le \ddot{q}_{max}`$
* Sometimes jerk limits

> Trajectories are *physical*. Paths are *geometric*.

In this repo, a trajectory is what a time parameterizer's `compute()` returns: time stamps and joint positions, plus,
with `derivatives=True`, the joint velocities and accelerations at the same times
(`t, q, qd, qdd = ToppraTimeParameterizer(v_max, a_max).compute(path, derivatives=True)`, and the same for
`RuckigTimeParameterizer`). Those four arrays are what a robot controller consumes, so
`parameterization.trajectory_export` writes them out: `save_csv` for a spreadsheet or a plot, and
`save_joint_trajectory` for a JSON file with the fields of ROS 2's `trajectory_msgs/JointTrajectory`. Chapter 10 shows
what a controller does with each of them.

---

## 4. The Missing Link: Time Parameterization

To go from path → trajectory, we introduce:

```math
s = s(t)
```

Then:

```math
q(t) = q(s(t))
```

This is called **path parameterization**.

The entire problem now becomes:

> How fast can we move along the path *without violating limits*?

![Left: joint angles of the base, shoulder and elbow plotted against the path parameter s from 0 to 1, with no time axis at all. Right: the base joint plotted against time for two timings of that same path, a fast one finishing in 2.81 s and a conservative one in 4.62 s.](figures/07_path_vs_trajectory.png)
*What to notice: the left plot is the whole path, and it never says when. The right plot shows two timings of that one path: the fast one allows 2.5 rad/s and 3 rad/s², the conservative one 1 rad/s and 1.2 rad/s². The curves differ only in how fast s advances.*

<trajectory-scrubber data-waypoints="20" data-timing="one"><em>Interactive widget: on the course website, scrub one path through time under three timings, and change how many waypoints describe it.</em></trajectory-scrubber>

---

## 5. Why “Just Scale the Speed” Is Wrong

A common intuition:

> “If the robot moves too fast, just reduce the speed.”

This works, but it wastes time:

* Each joint moves at $`q'_i(s)\,\dot{s}`$: one shared $`\dot{s}`$, so the joint with the largest $`q'_i`$ hits its limit first, and which joint that is changes along the path.
* Acceleration also depends on the path's curvature: $`\ddot{q} = q''(s)\,\dot{s}^2 + q'(s)\,\ddot{s}`$.
* Slowing the whole motion down uniformly does make it feasible: stretching time by a factor $`k`$ divides velocities by $`k`$ and accelerations by $`k^2`$. But one global factor, set by the hardest point of the path, wastes time everywhere else (Lynch & Park, *Modern Robotics*, chapter 9).

### The exception

* A true corner (a kink) in joint space
* There the only feasible speed is zero: no amount of uniform slowing makes a nonzero-speed corner feasible

Uniform speed scaling is **not constraint-aware**: it can be made safe, but not fast.

---

## 6. Waypoints Do Not Equal Time

A common misconception:

> “More waypoints (or closer waypoints) make the robot move slower and more carefully.”

Reality:

* Waypoints define geometry only
* The time parameterizer decides how fast to move along that geometry, whatever the waypoint count
* Controllers interpolate internally

Increasing speed does **not**:

* Remove waypoints
* Change path topology

> Waypoints are not a timing mechanism.

The opposite mistake is just as real: a time parameterizer that treats every waypoint as a place to **stop** turns waypoint count straight into execution time. In this repo, `ToppraTimeParameterizer` therefore times the waypoints as one continuous curve by default and stops at each waypoint only if you ask for `mode="stop_at_waypoints"` (see [TOPP-RA, section 12](08_toppra.md)).

---

## 7. Path Derivatives and Constraints

Given a path $`q(s)`$:

```math
\dot{q} = q'(s) \cdot \dot{s}
```

```math
\ddot{q} = q''(s) \cdot \dot{s}^2 + q'(s) \cdot \ddot{s}
```

Joint limits impose constraints on $`\dot{s}`$ and $`\ddot{s}`$.

This turns timing into a problem with a single degree of freedom, $`s`$, solved in the $`(s, \dot{s})`$ phase plane: the subject of [chapter 08](08_toppra.md).

---

## 8. Time-Optimal Path Parameterization (TOPP)

Given:

* A fixed path
* Velocity and acceleration limits

Find:

> The fastest valid $`s(t)`$

This is the **TOPP problem**.

Key insight:

* Geometry first
* Timing second

---

## 9. Why This Separation Is Intentional

Separating planning and timing:

* Simplifies planners
* Enables reuse of paths
* Allows swapping timing algorithms

This is why:

* OMPL's geometric planners (the ones used here) ignore dynamics (OMPL's `control` module has kinodynamic planners, but they are much slower)
* TOPP-RA exists
* Ruckig exists

Each layer solves one problem well.

---

## 10. What Path Parameterization Does *Not* Do

Path parameterization:

* ❌ Does not search for a new path. (This repo's default TOPP-RA mode does round the path's corners by up to `max_deviation` = 0.01 rad, without re-checking collisions; on demo 07's raw path it strays up to 0.0067 rad. Use `mode="stop_at_waypoints"` to follow the polyline exactly.)
* ❌ Does not fix collisions
* ❌ Does not optimize geometry

If the path is bad:

* Timing cannot save it

### Where the geometry can still change after the collision check

The planner checks its path, but three later steps move the arm along a slightly different curve. Only some of them
are checked again:

| Step | Changes the geometry? | Checked again? |
|---|---|---|
| Shortcutting ([chapter 06](06_path_smoothing.md)) | Yes: straight lines replace whole stretches | **Yes**, each new line every `step_size` (0.05 rad) |
| `smooth_path`'s spline (chapter 06) | Yes: it rounds every corner and can bulge out | **Yes**, the whole curve every 0.05 rad, against obstacles and joint limits; if it fails, the path falls back to the checked polyline |
| TOPP-RA, `mode="smooth"` (the default, [chapter 08](08_toppra.md)) | Slightly: its own spline through the waypoints may stray up to `max_deviation` = 0.01 rad from each segment (measured at 8 points per segment) | **No.** 0.01 rad moves the tool by at most about 11 mm (the UR5's largest position gain is about 1.09 m per rad of joint motion) (0.0067 rad on demo 07's path), and the capsules enclose the real links. `mode="stop_at_waypoints"` strays by nothing |
| Ruckig, as wrapped here ([chapter 09](09_ruckig_vs_toppra.md)) | No: it stops at each waypoint and moves in straight lines between them | Nothing to check |
| The robot's controller ([chapter 10](10_controllers_and_execution.md)) | Yes: it interpolates between the points it is sent, then follows them with some error | **No, and the planner can't:** this happens on the robot. Chapter 10 measures it (0.03° to 2.64° in its demo, 0.84° from sparse waypoints). Keep a margin bigger than that, and send dense points |

So a path is collision-free only as far as the last check went, and every step after that needs a margin. The
[capstone](capstone.md) shows the other way: its referee times each segment, runs it through chapter 10's
controller, and checks the arm's *actual* simulated motion, not just the plan. A real robot can't do that before it
moves; a simulation can.

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/07_path_vs_trajectory.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/07_path_vs_trajectory.ipynb) *(the first visit downloads about 55 MB)*

Notebook 07 times one geometry three ways, shows how constant speed along the path breaks the acceleration limit
where the path curves, and raises v_max until the duration stops falling: the shortest duration the acceleration limit allows.

```bash
python demos/07_plan_and_time.py      # plan -> smooth -> time, in one table (seeded, same numbers every run)
python demos/07_trajectory_plots.py   # a matplotlib tour: joint profiles, limits, phase portrait, 3D path
```

`07_trajectory_plots.py` opens one window at a time; close each to see the next (or add `--headless` to skip them).

> [!TIP]
> **Break it.** "Just make it faster" and "the waypoints are where it stops" are both wrong. Demo 07 lets you test each with one flag.
>
> 1. **Change:** double the speed limit. **Predict:** twice the speed limit, half the time? **Then run:** `python demos/07_plan_and_time.py --v-max 2` **You should see:** the smoothed path go from `9.57 s` to only `6.29 s`, about a third faster, not 50 %. The acceleration ramps and the curvature in the bends don't depend on `v_max`. Even `--v-max 100` only reaches `5.86 s`.
> 2. **Change:** make TOPP-RA stop at every waypoint. **Predict:** which row suffers most: the 11-waypoint raw path or the 100-sample smoothed path? **Then run:** `python demos/07_plan_and_time.py --mode stop_at_waypoints` **You should see:** the smoothed path jump from `9.57 s` to `39.19 s` (100 stops), while the raw path barely changes (`21.78 s` to `22.30 s`): its corners are so sharp that the robot nearly stops there anyway.

## Check yourself

```bash
python -m exercises check 07      # rest_to_rest_duration(): the bang-coast-bang time TOPP-RA computes
python -m exercises challenge     # "fastest-trajectory": time a path faster than par, within the limits
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Is the path parameter s the same thing as time?</strong></summary>

**No.** s says *where* you are along the path (0 at the start, 1 at the end); t says *when*. A trajectory is the function s(t) that connects them.

</details>

<details>
<summary><strong>Can any path be made feasible just by moving slowly enough?</strong></summary>

**Any smooth path, yes.** Slowing down by a factor k divides velocities by k and accelerations by k². A true corner is the exception: there the arm must come to a full stop.

</details>

<details>
<summary><strong>Does time parameterization ever change the path?</strong></summary>

**In principle no, in this repo's default slightly.** TOPP-RA's default mode rounds the corners by up to 0.01 rad (0.0067 rad on demo 07's path) without a new collision check. `mode="stop_at_waypoints"` follows the polyline exactly.

</details>

## Exercises

1. **Velocity limits at the extreme.** Run `python demos/07_plan_and_time.py --v-max 100` (100 rad/s, far beyond any real robot). Does the trajectory duration decrease significantly compared to realistic limits? Where does the bottleneck shift when velocity is unconstrained? (Time the same path in a notebook and plot `np.gradient(np.gradient(q, t, axis=0), t, axis=0)`, or use `demos/07_trajectory_plots.py`.)

2. **Why linear interpolation fails.** Suppose you have `q_start` and `q_goal` and you naively compute velocity as `v = (q_goal - q_start) / T` for some chosen duration `T`. Give a concrete counterexample with numbers: choose a `q_start`, `q_goal`, and `T` such that this velocity violates an acceleration limit of 2 rad/s² (the one demo 07 uses; the UR5's URDF itself defines no acceleration limit) at the start of motion, even though the average velocity is within bounds.

3. **Can time-parameterization make a safe path unsafe?** Section 10 states that path parameterization does not fix collisions. But could it introduce a new collision? Describe the conditions under which a path that is collision-free at the planner's check resolution becomes unsafe after time parameterization is applied and a real controller executes it. (Hint: think about controller interpolation between sparse waypoints, and about the curve the default TOPP-RA mode fits through them. How far may it stray? Look up `max_deviation`.)

4. **Path parameter vs time.** Write a short Python snippet that takes a 10-waypoint path and computes `s` (arc-length parameterization, normalized to [0,1]) for each waypoint. Then plot `q[joint_0]` against `s` and against waypoint index. Why do these two plots look different, and which one is more meaningful as input to TOPP-RA?

## Further reading

* K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017, chapter 9 (time scaling of a path).
* J. E. Bobrow, S. Dubowsky and J. S. Gibson, *Time-optimal control of robotic manipulators along specified paths*, IJRR 4(3), 1985, and K. G. Shin and N. D. McKay, *Minimum-time control of robotic manipulators with geometric path constraints*, IEEE TAC 30(6), 1985. The two papers that set up the TOPP problem.
* H. Pham and Q.-C. Pham, *A new approach to time-optimal path parameterization based on reachability analysis*, IEEE T-RO 34(3), 2018. The algorithm of [chapter 08](08_toppra.md).

---

**Previous:** [06 Path smoothing](06_path_smoothing.md) · **Next:** [08 TOPP-RA](08_toppra.md)
