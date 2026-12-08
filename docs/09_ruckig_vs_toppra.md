# Ruckig vs TOPP-RA (Fastest Along a Path vs Fastest From Here)

> TOPP-RA is optimal along a fixed path.
> Ruckig is optimal from wherever the robot is now, with bounded jerk.

## At a glance

- You will **explain** the different problems TOPP-RA and Ruckig solve: fastest along a fixed path vs fastest from the current state, jerk-limited.
- You will **predict** how much of a duration gap comes from the jerk limit and how much from stopping at waypoints.
- You will **compute** the time a jerk limit adds to a speed-up, and check it against Ruckig itself.
- **Time:** ~20 min reading + ~15 min demo and notebook. **Prerequisites:** [08 TOPP-RA](08_toppra.md).

---

## 1. Different Problems, Same Confusion

Both TOPP-RA and Ruckig deal with:

* Velocity limits
* Acceleration limits
* Jerk limits (Ruckig)

But they solve **different problems**.

---

## 2. TOPP-RA Assumptions

TOPP-RA assumes:

* Full path known in advance
* Static environment
* A few milliseconds per solve are acceptable (fast enough to re-time a new path, not to run inside a 1 kHz loop)

It optimizes:

* Total execution time along that path

This is a **global optimization problem**.

---

## 3. Ruckig Assumptions

Ruckig assumes:

* Control loop execution
* New targets arriving every cycle
* Disturbances and replanning

It optimizes:

* Time, subject to jerk limits as well as velocity and acceleration limits, so the motion is smooth by construction
* From *any* current state (position, velocity, acceleration) to a target state, in microseconds

This is a **local, online problem**.

---

## 4. Mathematical Framing Difference

### TOPP-RA

* Optimizes (s(t)) globally
* Uses reachability analysis
* Solves LPs along the path

### Ruckig

* Solves a boundary-value problem from the current state to the target state
* Analytic jerk-limited (7-phase) polynomial profiles; switching times come from solving low-order polynomial
  equations, then all joints are synchronized: no iterative optimization (Berscheid & Kröger 2021)

> Both are time-optimal, for different problems. TOPP-RA is optimal *along a given path*. Ruckig is optimal *from the current state to a target state*, but it does not follow an arbitrary path in between. (This repo's `RuckigTimeParameterizer` keeps the arm on straight segments by moving all joints along one shared progress variable, and stops at each waypoint.)

---

## 5. Jerk Is the Deciding Factor

TOPP-RA:

* Limits velocity and acceleration only
* The **path** acceleration s̈ is piecewise constant (constant on each grid interval) and often switches straight
  between its bounds, so joint acceleration jumps and jerk is **unbounded**.
  The `peak |jerk|` column of demo 09 only measures the sample spacing: double the samples and it roughly doubles.

Ruckig:

* Explicit jerk constraints
* Acceleration ramps, so the motion is much smoother

![Position, velocity, acceleration and jerk over time for the same path timed by TOPP-RA (1.95 s, dashed) and by Ruckig (2.56 s, solid). TOPP-RA's acceleration jumps straight between +3 and -3 rad/s² and its jerk shows tall spikes at every switch; Ruckig's acceleration ramps up and down in trapezoids, and its jerk is a square wave at its ±12 rad/s³ limit (apart from one small finite-difference blip near 1.3 s).](figures/09_ruckig_vs_toppra.png)
*What to notice: most of Ruckig's extra 0.6 s here comes from the jerk limit: it may not jump. A small part (0.05 s) comes from stopping at the middle waypoint, which this repo's Ruckig wrapper always does. Every vertical edge in TOPP-RA's acceleration plot is a jerk spike that a gearbox feels.*

<ruckig-vs-toppra data-preset="chapter09"><em>Interactive widget: on the course website, change Ruckig's jerk limit on demo 09's path and see how much of its extra time is the jerk limit and how much the stop at q_mid.</em></ruckig-vs-toppra>

Controllers *love* jerk-bounded trajectories.

---

## 6. Online Replanning Reality

In real systems:

* Goals change
* Sensors update
* Humans interfere

TOPP-RA:

* Must be rerun on a whole new path
* Takes milliseconds per solve

Ruckig:

* Recomputes in microseconds (about 2 µs per 6-joint call here)
* Designed for this scenario

---

## 7. Safety and Predictability

Ruckig guarantees:

* Continuous position, velocity and acceleration, with jerk bounded by j_max (jerk itself is piecewise
  constant: it jumps between -j_max, 0 and +j_max)
* Predictable stopping behavior

This matters for:

* Collaborative robots
* Safety certification

Optimality is secondary.

---

## 8. Architectural Placement

```
Path (OMPL)
   ↓
Optional TOPP-RA (offline)
   ↓
Ruckig (online)
   ↓
Controller
```

Some systems:

* Skip the path-timing step entirely
* Let Ruckig handle timing between targets

Others do both. MoveIt, for example, times a planned path with a time-optimal path parameterization (TOTG by
default, Kunz & Stilman 2012) and can then smooth it with Ruckig.

So the two answer different questions. TOPP-RA: *what is the fastest timing along this fixed path?* Ruckig:
*what is the fastest jerk-limited motion from where I am **right now** to that target?* For optimizing the path
itself, not just its timing, see [appendix A1](A1_ceres_and_trajectory_optimization.md).

---

## 9. Why Research Loves TOPP-RA

* Clean math
* Strong guarantees
* Benchmark-friendly

Why controllers often reach for something else:

* Environments change, and a new target can arrive mid-motion
* Bounding jerk costs time: 28–56 % on this chapter's short moves (less on long ones, where the ramps are a small
  fraction). Many applications still pay it, because smoothness and the ability to react matter more than the last
  fraction of a second.

---

## 10. When TOPP-RA Is Still the Right Tool

Use TOPP-RA when:

* Path is long and fixed
* Time truly matters
* Motion is offline

Examples:

* Timing a planner's fixed collision-free path as fast as the limits allow (the time-parameterization step of a
  MoveIt-style pipeline)
* Repeated pick-and-place or palletizing cycles on fixed paths, where every saved 0.1 s compounds

(Welding and machining are not good examples: they run at a prescribed tool speed along the path, not at minimum
time.)

---

## 11. When Ruckig Is the Right Tool

Use Ruckig when:

* Motion is interactive
* Replanning is frequent
* Smoothness matters

Examples:

* Pick-and-place with targets that change mid-motion (e.g. from vision)
* Human–robot collaboration

---

## Run it

[Watch the video](https://autonomics-labs.github.io/arm-planning-videos/#09-ruckig-vs-toppra): *Where does Ruckig's extra time go?*, narrated, with captions.

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/09_ruckig_vs_toppra.ipynb)

*Not in the browser beta: this notebook is about Ruckig, which has no browser build, so use Colab or a local install.*

```bash
python demos/09_toppra_vs_ruckig.py   # the same path timed by TOPP-RA (two ways) and Ruckig, with jerk plots
```

```text
                          duration  peak |acc|  peak |jerk|
TOPP-RA, smooth             1.20 s      2.00        288.9
TOPP-RA, stop at q_mid      1.67 s      2.00        449.3
Ruckig                      2.61 s      1.69          5.3
```

> [!TIP]
> **Break it.** Ruckig is 0.94 s slower than TOPP-RA with the same stop. Is that the jerk limit, or something else?
>
> 1. **Change:** make jerk nearly free. **Predict:** how close does Ruckig get to "TOPP-RA, stop at q_mid"? **Then run:** `python demos/09_toppra_vs_ruckig.py --j-max 1000` **You should see:** Ruckig drop to `1.67 s`, exactly TOPP-RA's time with the same stop. The whole gap was the jerk limit; the rest of the gap to `1.20 s` is the stop itself.
> 2. **Change:** a very gentle jerk limit. **Predict:** will Ruckig still reach `a_max = 2`? **Then run:** `python demos/09_toppra_vs_ruckig.py --j-max 1` **You should see:** `4.46 s`, and a peak acceleration of only `0.58`. The segments are too short for the acceleration to finish ramping up to the limit, so `a_max` is never reached.

## Check yourself

```bash
python -m exercises check 09      # jerk_limited_ramp_time(): what a jerk limit costs, checked against Ruckig
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Why is Ruckig slower than TOPP-RA on the same move?</strong></summary>

**Mostly the jerk limit.** In this chapter's figure the 0.61 s gap is 0.56 s from limiting jerk and only 0.05 s from stopping at the waypoint.

</details>

<details>
<summary><strong>Can TOPP-RA start from a moving robot?</strong></summary>

**Yes, but only along a path fixed in advance,** and only if the robot's current velocity points along that path. It also has no way to take the current acceleration into account. Ruckig takes the full state (position, velocity, acceleration) and any target state.

</details>

<details>
<summary><strong>Is jerk continuous in a Ruckig trajectory?</strong></summary>

**No.** Jerk is bounded but piecewise constant: it jumps between −j_max, 0 and +j_max. What Ruckig makes continuous is position, velocity and acceleration.

</details>

<details>
<summary><strong>Does Ruckig follow the path between your waypoints?</strong></summary>

**Only because of how this repo uses it.** Ruckig plans from one state to another; it does not follow an arbitrary path. The wrapper keeps the path by moving along each straight segment from rest to rest.

</details>

## Exercises

1. **What makes Ruckig "online".** Section 6 says Ruckig recomputes in microseconds. Identify the specific algorithmic property that makes this possible — it uses analytic polynomial profiles rather than iterative optimization. Write a one-paragraph explanation of why an analytic solution is possible for the single-axis, jerk-bounded minimum-time problem, and why TOPP-RA cannot offer the same.

2. **Compare durations.** Both parameterizers in this repo accept the same path format. Write a function `compare_parameterizers(path, v_max, a_max, j_max)` (Ruckig also needs the jerk limit: `RuckigTimeParameterizer(v_max, a_max, j_max)`) that runs both `ToppraTimeParameterizer` and the Ruckig-based parameterizer on the same path and returns a dict with both durations and the percentage difference. Run it on the output of `demos/07_plan_and_time.py`. Which is faster, and by how much? Note that this repo's Ruckig wrapper stops at every waypoint, while TOPP-RA by default times the path as one curve. For a fair comparison, with the same stops, also run TOPP-RA with `mode="stop_at_waypoints"`. How much of the difference comes from the algorithm, and how much from the stops?

3. **Mid-motion replanning.** A robot is already moving at joint velocity `v_current` (and some acceleration) when a new goal arrives. Ruckig takes the full current state `(q, q̇, q̈)` and any target state. TOPP-RA can start from a moving state too (`compute_trajectory(sd_start, sd_end)` accepts a non-zero start path speed), but only along a path that is fixed in advance, only if the current velocity points along that path's tangent (q̇ = q'(0)·ṡ₀), and without any say over the current acceleration. Explain which of these breaks when a new goal arrives mid-motion, and what you would have to compute first (a new path that starts tangent to the current velocity) before TOPP-RA could help.

4. **Jerk profiles.** Run `demos/09_toppra_vs_ruckig.py` and plot the jerk (third derivative of joint position) for both parameterizers. TOPP-RA does not explicitly bound jerk. Ruckig does. Describe what the jerk profiles look like for each, and explain why jerk matters for the physical hardware (gearbox wear and vibration).

---

**Previous:** [08 TOPP-RA](08_toppra.md) · **Next:** [10 Controllers and execution](10_controllers_and_execution.md)
