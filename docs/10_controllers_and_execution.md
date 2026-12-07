# Controllers and Execution

> Planning ends when physics begins.

This document explains **how trajectories are actually executed**, why controllers matter more than planners, and why most failures happen *after* planning succeeds.

## At a glance

- **Explain** the difference between position, velocity and torque control, and what each expects from a trajectory.
- **Separate** what feedforward does (apply the torque the plan needs) from what feedback does (correct what is left).
- **Measure** how sparse waypoints and latency turn a perfect plan into a sloppy motion, in a 1 kHz joint simulation.
- **Time:** ~15 min reading + ~10 min demo. **Prerequisites:** [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md).

---

## 1. Planning vs Execution (The Hard Truth)

A planner outputs:

* Joint positions
* Possibly velocities and accelerations

A robot executes:

* Motor torques
* Under noise, delay, and friction

> A perfect trajectory does not guarantee perfect motion.

---

## 2. Types of Controllers

### Position Control

* Commands joint positions
* Controller handles everything else
* Most common in industrial arms

Pros:

* Simple
* Robust

Cons:

* Limited dynamic awareness

---

### Velocity Control

* Commands joint velocities
* Requires smooth trajectories

Used when:

* Online replanning
* Reactive systems

---

### Torque Control

* Commands torques directly
* Full dynamics required

Pros:

* Most expressive

Cons:

* Hard to tune
* Unsafe without care

---

## 3. Why Smoothness Matters

Controllers assume:

* Bounded acceleration
* Bounded jerk

Violations cause:

* Tracking error
* Vibrations
* Hardware wear

This is why:

* Ruckig enforces jerk limits ([chapter 09](09_ruckig_vs_toppra.md))
* Trajectory optimizers smooth whole trajectories ([appendix A1](A1_ceres_and_trajectory_optimization.md))

---

## 4. Feedforward vs Feedback

### Feedback

* Corrects error
* Always present

### Feedforward

* Uses planned velocity/acceleration
* Reduces error proactively

Good execution requires both. In this repo's controller demo (below), feedforward cuts the tracking error from
0.56° to 0.03° on the same trajectory.

---

## 5. Why Controllers Fail Even With Valid Plans

Common reasons:

* Discrete waypoints too sparse
* Sudden velocity changes
* Latency between planner and controller
* Mismatch between model and hardware

Planning must respect **controller assumptions**.

---

## 6. Execution in Real Systems

### MoveIt

* Sends trajectories to `ros_control`
* Controller interpolates between points

### Industrial Controllers

* Expect time-parameterized splines
* Reject discontinuities

---

## 7. Mental Model

Think of execution as:

> Driving a car with suspension.

The road (trajectory) must be smooth enough for the suspension (controller) to handle.

---

## 8. Takeaway

* Planners create intent
* Controllers face reality
* Smoothness beats optimality

If execution fails, look *downstream*, not upstream.

---

## 9. What Comes Next

That completes the main path, from configuration space to a trajectory a controller can follow. Two appendices go
deeper into the optimization behind the timing layer:

* [A1: Ceres and trajectory optimization](A1_ceres_and_trajectory_optimization.md): when you optimize a whole trajectory instead of timing a fixed path
* [A2: Seidel and linear programming](A2_seidel_and_linear_programming.md): the tiny LPs inside TOPP-RA

Or go back to the [course map](../README.md#course-map) and pick a demo to break.

---

## Run it

```bash
python demos/10_tracking_controller.py
```

It times a fixed 3-waypoint UR5 motion with TOPP-RA (2.05 s), then simulates each joint as a motor with inertia and
friction, driven at 1 kHz by PD feedback plus feedforward. The controller's inertia model is deliberately 10 % wrong,
because a real robot never matches its model. It prints the worst tracking error against the plan and plots the
error of every joint over time (`--headless` skips the plot).

> [!TIP]
> **Break it.** Each flag changes one thing about how the plan reaches the motors. The baseline tracks the plan
> to within **0.03°**. Predict each number before you run it.
>
> 1. **Turn off feedforward:** `python demos/10_tracking_controller.py --no-feedforward`. **Predict:** feedback
>    corrects every error, so not much changes? **You should see** **0.56°**, about 20× worse. Feedback can only
>    react to an error that already exists, so it always trails the plan where the arm accelerates hardest.
> 2. **Send fewer waypoints:** `--waypoint-dt 0.2` gives the controller one waypoint every 200 ms with straight
>    lines in between, the way a naive position interface would. **You should see** **0.84°**: the arm faithfully
>    follows the straight lines and so cuts the corners of the planned curve. Try `--waypoint-dt 0.05` (**0.08°**).
> 3. **Add 30 ms of latency:** `--latency 0.03`. **Predict:** a few hundredths of a second, so barely visible?
>    **You should see** **2.64°**, the worst of all three: the arm trails the plan by about speed × delay, and
>    the base joint moves at up to 2 rad/s.
>
> Bonus: `--model-error 0` (a perfect model) brings feedforward down to **0.01°**. That is why controllers are
> tuned on the real hardware.

## Check yourself

There is no auto-checked exercise for this chapter yet. Use the demo instead: before each run, write down your
predicted error and see how close you get. The `fastest-trajectory` challenge (`python -m exercises challenge`)
is a good next step: it asks for a fast trajectory that still respects the limits a controller depends on.

## Exercises

1. **Controller mode mismatch.** A position-control interface receives a trajectory with 500 waypoints evenly spaced in time at 1 ms apart. A velocity-control interface receives the same trajectory. Describe what each controller does between waypoints. Which interface is more sensitive to gaps in the trajectory, and why? What happens to a velocity-controlled robot if the trajectory publisher stops sending commands mid-motion?

2. **Feedforward contribution.** Section 4 describes feedforward as using planned velocity/acceleration to reduce tracking error proactively. Write a one-paragraph explanation of why feedforward helps specifically at the start of a fast motion segment — where feedback (which reacts to error) is least helpful. What would you observe in the joint position error plot if feedforward were disabled on a trajectory with a high initial acceleration?

3. **Sparse waypoints and interpolation artifacts.** (Check your estimate with `demos/10_tracking_controller.py --waypoint-dt 0.1`.) Section 5 lists "discrete waypoints too sparse" as a failure mode. Suppose a controller linearly interpolates between waypoints 100 ms apart, but the planned trajectory has a smooth curve that deviates significantly from linear over that interval. Estimate (geometrically) the maximum position error this introduces as a function of path curvature and waypoint spacing. What waypoint spacing would keep this error below 1 mm for a typical industrial arm move?

---

**Previous:** [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md) · **Next:** [A1 Ceres and Trajectory Optimization](A1_ceres_and_trajectory_optimization.md)
