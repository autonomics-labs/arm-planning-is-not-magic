# Ruckig vs TOPP-RA (Why Industry Chooses Ruckig)

> TOPP-RA is optimal.
> Ruckig is practical.

## At a glance

- You will **explain** the different problems TOPP-RA and Ruckig solve: fastest along a fixed path vs fastest from the current state, jerk-limited.
- You will **predict** how much of a duration gap comes from the jerk limit and how much from stopping at waypoints.
- You will **compute** the time a jerk limit adds to a speed-up, and check it against Ruckig itself.
- **Time:** ~20 min reading + ~15 min demo and notebook. **Prerequisites:** [08 TOPP-RA](08_toppra.md).

This document explains **why modern industrial robots overwhelmingly favor Ruckig-style online trajectory generation**, even though TOPP-RA offers stronger theoretical guarantees.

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
* Offline computation acceptable

It optimizes:

* Total execution time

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

* Solves a boundary-value problem
* Polynomial motion profiles
* Closed-form time computation

> Both are time-optimal, for different problems. TOPP-RA is optimal *along a given path*. Ruckig is optimal *from the current state to a target state*, but it does not follow an arbitrary path in between. (This repo's `RuckigTimeParameterizer` keeps the arm on straight segments by moving all joints along one shared progress variable, and stops at each waypoint.)

---

## 5. Jerk Is the Deciding Factor

TOPP-RA:

* Limits velocity and acceleration only
* Acceleration switches instantly between +a_max and -a_max, so jerk is **unbounded** (see the `peak |jerk|` column of demo 09)

Ruckig:

* Explicit jerk constraints
* Acceleration ramps, so the motion is much smoother

![Position, velocity, acceleration and jerk over time for the same path timed by TOPP-RA (1.95 s, dashed) and by Ruckig (2.56 s, solid). TOPP-RA's acceleration jumps straight between +3 and -3 rad/s² and its jerk shows tall spikes at every switch; Ruckig's acceleration ramps up and down in trapezoids, and its jerk is a square wave at its ±12 rad/s³ limit (apart from one small finite-difference blip near 1.3 s).](figures/09_ruckig_vs_toppra.png)
*What to notice: Ruckig is slower here only because it may not jump. Every vertical edge in TOPP-RA's acceleration plot is a jerk spike that a gearbox feels.*

Controllers *love* jerk-bounded trajectories.

---

## 6. Online Replanning Reality

In real systems:

* Goals change
* Sensors update
* Humans interfere

TOPP-RA:

* Must be rerun
* Computationally heavy

Ruckig:

* Recomputes in microseconds
* Designed for this scenario

---

## 7. Safety and Predictability

Ruckig guarantees:

* Continuity up to jerk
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

Many systems:

* Skip TOPP-RA entirely
* Let Ruckig handle timing

---

## 9. Why Research Loves TOPP-RA

* Clean math
* Strong guarantees
* Benchmark-friendly

Why industry often doesn’t:

* Environments change
* A few percent of cycle time rarely beats smoothness and reactivity

---

## 10. When TOPP-RA Is Still the Right Tool

Use TOPP-RA when:

* Path is long and fixed
* Time truly matters
* Motion is offline

Examples:

* Industrial welding
* Preplanned machining

---

## 11. When Ruckig Is the Right Tool

Use Ruckig when:

* Motion is interactive
* Replanning is frequent
* Smoothness matters

Examples:

* Pick-and-place
* Human–robot collaboration

---

## 12. Final Takeaway

> TOPP-RA answers: *What is the fastest possible motion?*
>
> Ruckig answers: *What is the best motion **right now**?*

Industry chooses the second question.

---

## 13. What Comes Next

We now understand:

* Geometry
* Planning
* Timing

The final layer remains:

> How does this become control signals?

That is [chapter 10, Controllers and Execution](10_controllers_and_execution.md). For trajectory optimization beyond time parameterization, see [appendix A1, Ceres and trajectory optimization](A1_ceres_and_trajectory_optimization.md).

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/08_timing_comparison.ipynb)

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
> 2. **Change:** a very gentle jerk limit. **Predict:** will Ruckig still reach `a_max = 2`? **Then run:** `python demos/09_toppra_vs_ruckig.py --j-max 1` **You should see:** `4.46 s`, and a peak acceleration of only `0.58`. The segments are too short for the acceleration to finish ramping up to the limit, so `a_max` never binds.

## Check yourself

```bash
python -m exercises check 09      # jerk_limited_ramp_time(): what a jerk limit costs, checked against Ruckig
```

## Exercises

1. **What makes Ruckig "online".** Section 6 says Ruckig recomputes in microseconds. Identify the specific algorithmic property that makes this possible — it uses closed-form polynomial profiles rather than iterative optimization. Write a one-paragraph explanation of why a closed-form solution is possible for the single-axis, jerk-bounded minimum-time problem, and why TOPP-RA cannot offer the same.

2. **Compare durations.** Both parameterizers in this repo accept the same path format. Write a function `compare_parameterizers(path, v_max, a_max)` that runs both `ToppraTimeParameterizer` and the Ruckig-based parameterizer on the same path and returns a dict with both durations and the percentage difference. Run it on the output of `demos/07_plan_and_time.py`. Which is faster, and by how much? Note that this repo's Ruckig wrapper stops at every waypoint, while TOPP-RA by default times the path as one curve. For an apples-to-apples comparison, also run TOPP-RA with `mode="stop_at_waypoints"`. How much of the difference comes from the algorithm, and how much from the stops?

3. **Mid-motion replanning.** If a robot is already moving at joint velocity `v_current` when a new goal arrives, Ruckig handles this naturally because it takes current state `(q, v, a)` as input. TOPP-RA cannot. Explain precisely why: what assumption in TOPP-RA's problem formulation breaks when the start state has nonzero velocity? What would you have to do to use TOPP-RA for mid-motion replanning?

4. **Jerk profiles.** Run `demos/09_toppra_vs_ruckig.py` and plot the jerk (third derivative of joint position) for both parameterizers. TOPP-RA does not explicitly bound jerk. Ruckig does. Describe what the jerk profiles look like for each, and explain why jerk matters for the physical hardware (gearboxes, vibration, torque ripple).

---

**Previous:** [08 TOPP-RA](08_toppra.md) · **Next:** [10 Controllers and execution](10_controllers_and_execution.md)
