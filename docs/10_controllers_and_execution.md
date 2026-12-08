# Controllers and Execution

> Planning ends when physics begins.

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

* Commands motor torques directly
* A plain joint PD works, but good tracking needs a dynamics model: at least gravity compensation g(q), and for
  computed-torque control the full M(q), C(q, q̇) and g(q) (Lynch & Park 2017, §11.4). This chapter's demo is a
  torque controller with the simplest model there is: one inertia and one friction number per joint.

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

TOPP-RA's own trajectories don't bound jerk: their acceleration jumps by design (chapter 08, and Break-it 4 below).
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
0.56° to 0.03° on the same trajectory, in a simulation of one joint at a time with no gravity (the box below says what
that leaves out).

---

## 5. Why Controllers Fail Even With Valid Plans

Common reasons:

* Discrete waypoints too sparse
* Sudden velocity changes
* Latency between planner and controller
* Mismatch between model and hardware

Planning must respect **controller assumptions**.

Think of it as driving a car with suspension: the road (trajectory) must be smooth enough for the suspension
(controller) to handle. Margin beats optimality: a time-optimal trajectory rides some limit at every instant and leaves the controller no
room to correct errors. Time with limits a little below the hardware's (e.g. 80–90 %), and bound jerk where
vibration matters. If execution fails, check both ends: is the trajectory smooth and within limits (upstream), and
does the controller get it on time and with a good model (downstream)?

---

## 6. Execution in Real Systems

### MoveIt

MoveIt sends the timed trajectory to `joint_trajectory_controller` (ros_control / ros2_control), which interpolates
between points: linearly if you send only positions, with cubic or quintic splines if you also send velocities (and
accelerations). Send them.

### Industrial Controllers

Their own programs use built-in motion commands with blending. When you stream setpoints instead (UR `servoj`,
KUKA RSI, ABB EGM), they expect a smooth, fixed-rate stream. A jump is either filtered, which adds lag, or stops
the robot with a following-error or limit fault.

### Your own robot: the file to send

Whatever the interface, send what the parameterizer computed: positions, velocities and accelerations at each time
stamp, so the controller interpolates the planned curve instead of guessing it. `parameterization.trajectory_export`
writes them out ([chapter 07](07_path_vs_trajectory.md)). This saves demo 10's motion:

```python
import importlib

import numpy as np

from core.robot_model import UR5RobotModel
from parameterization import ToppraTimeParameterizer
from parameterization.trajectory_export import save_csv, save_joint_trajectory

demo = importlib.import_module("demos.10_tracking_controller")  # this chapter's 3-waypoint motion and limits
v_max, a_max = np.full(6, demo.V_MAX), np.full(6, demo.A_MAX)
t, q, qd, qdd = ToppraTimeParameterizer(v_max, a_max).compute(demo.WAYPOINTS, derivatives=True)
names = [joint.name for joint in UR5RobotModel().kinematics.joints]
save_joint_trajectory("plan.json", t, q, qd, qdd, joint_names=names)  # ROS 2 trajectory_msgs/JointTrajectory fields
save_csv("plan.csv", t, q, qd, qdd, joint_names=names)  # one row per time stamp: s, rad, rad/s, rad/s²
print(f"{len(t)} points over {t[-1]:.2f} s")
```

`plan.json` uses the message's own field names, so a ROS 2 node can fill a `JointTrajectory` from it. `plan.csv`
suits a vendor's streaming interface or your own: resample it at the controller's rate. Either way, check the joint
order and the units (radians) against your robot's driver before the first run.

---

## Run it

[Watch the video](https://autonomics-labs.github.io/arm-planning-videos/#10-controllers-and-execution): *Feedforward, feedback, and the delay no gain fixes*, narrated, with captions.

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/10_controllers_and_execution.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/10_controllers_and_execution.ipynb) *(the first visit downloads about 55 MB)*
The companion notebook, [10_controllers_and_execution.ipynb](../notebooks/10_controllers_and_execution.ipynb), takes
the same controller apart one effect at a time: feedforward vs feedback, waypoint spacing, latency and model mismatch.

```bash
python demos/10_tracking_controller.py
```

It times a fixed 3-waypoint UR5 motion with TOPP-RA (2.05 s), then simulates each joint as a motor with inertia and
friction, driven at 1 kHz by PD feedback plus feedforward. The controller's inertia model is deliberately 10 % wrong,
because a real robot never matches its model. It prints the worst tracking error against the plan and plots the
error of every joint over time (`--headless` skips the plot).

> [!WARNING]
> **What this simulation leaves out, and what changes on a real arm.** Each joint here is a motor driving one fixed
> inertia, on its own. A real UR5 differs in two ways that matter more than anything the Break-its below change:
>
> - **Gravity.** The shoulder holds the arm up all the time: about 15 N·m at this demo's first waypoint, 29 N·m at
>   its second, and 52 N·m with the arm stretched out level (from the URDF's link masses). With this demo's shoulder
>   gain (Kp ≈ 730 N·m/rad), a controller with no gravity model sags until its error times Kp matches that torque:
>   about 1.2–2.3° along this demo's path and 4.1° stretched out, against the 0.03° below. Real controllers add
>   gravity compensation g(q) before anything else.
> - **Coupling, and an inertia that changes with the pose.** The arm's inertia matrix M(q) has off-diagonal terms,
>   so accelerating one joint pushes on the others. Its diagonal changes with the configuration: the shoulder's
>   inertia is about 4× larger stretched out than folded, and the base's about 13×. A fixed inertia per joint is
>   right in one pose only.
>
> So read this chapter's numbers as what each effect costs on an idealized arm. On a real arm, good tracking needs
> a dynamics model identified on the hardware: gravity compensation at least, or computed torque with the full M(q),
> C(q, q̇) and g(q) (Lynch & Park 2017, §11.4).

The plan's acceleration **jumps**: from 0 to the 3 rad/s² limit at the first instant, back to 0 at the end, and between
the limits at every switch in between. That is not a bug. TOPP-RA is time-optimal, so it accelerates as hard as the
limits allow from the very start: a bang-bang profile with unbounded jerk, by design
([chapter 08](08_toppra.md)). The feedforward torque, J·q̈, jumps with it. Break-it 4 below measures what that costs.

> [!TIP]
> **Break it.** Each flag changes one thing about how the plan reaches the motors. The baseline tracks the plan
> to within **0.03°**. Predict each number before you run it.
>
> 1. **Turn off feedforward:** `python demos/10_tracking_controller.py --no-feedforward`. **Predict:** feedback
>    corrects every error, so not much changes? **You should see** **0.56°**, about 16× worse. Feedback can only
>    react to an error that already exists, so it always trails the plan where the arm accelerates hardest.
> 2. **Send fewer waypoints:** `--waypoint-dt 0.2` gives the controller one waypoint every 200 ms with straight
>    lines in between, the way a naive position interface would. **You should see** **0.84°**: the arm faithfully
>    follows the straight lines and so cuts the corners of the planned curve. Try `--waypoint-dt 0.05` (**0.08°**).
> 3. **Add 30 ms of latency:** `--latency 0.03`. **Predict:** a few hundredths of a second, so barely visible?
>    **You should see** **2.64°**, the worst of all three: the arm trails the plan by about speed × delay. The
>    base joint peaks at 1.54 rad/s (below its 2 rad/s limit), and 1.54 rad/s × 0.03 s = 0.046 rad = 2.64°.
>
> 4. **Bound jerk:** `--jerk-limit 10` times the same waypoints with Ruckig ([chapter 09](09_ruckig_vs_toppra.md)):
>    the acceleration ramps up instead of jumping. **Predict:** much better tracking? **You should see** **0.03°**
>    again (RMS 0.01° instead of 0.02°), for a motion that takes 2.73 s instead of 2.05 s. Each joint here is one
>    rigid inertia, and following a torque step is no harder for it than following a ramp. On a real arm, gearboxes
>    and links are springs, and a torque step makes them ring: that vibration, which this simulation leaves out, is
>    what a jerk limit pays for, in time. Without feedforward the ramp helps a little more (0.48° instead of 0.56°),
>    partly because the jerk-limited motion is slower.
>
> Bonus: `--model-error 0` (a perfect model) brings feedforward down to **0.01°**. That is why the model behind
> feedforward is identified on the real hardware (measuring inertia and friction), not taken from a datasheet.

<tracking-controller><img src="assets/tracking_controller.png" alt="Two plots of joint tracking error over time from demos/10_tracking_controller.py: about 0.03 degrees with feedforward, up to 0.56 degrees without"></tracking-controller>

*Try it:* the same simulation as the demo, for the base joint (the one with the largest error in every run above).
Like the demo, it simulates that joint alone with a fixed inertia: no gravity (which the base, turning about a vertical
axis, doesn't feel), and none of the coupling or pose-dependent inertia of the box above. On a real arm the same
settings give larger errors, and they change with the pose.
The feedforward, waypoint, latency and model-error flags are controls here, plus the feedback gains the demo hard-codes. The dashed line is the exercise's
`delay_error()`: peak speed × latency.

## Check yourself

```bash
python -m exercises check 10      # control_torque(): PD + feedforward; delay_error(): what latency costs
python -m exercises challenge     # "fastest-trajectory": fast, but within the limits a controller depends on
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>If feedback corrects every error, why add feedforward?</strong></summary>

**Feedback needs an error before it acts.** Feedforward applies the torque the plan needs at the moment it needs it. In the demo, turning feedforward off makes the error about 16 times larger (0.03° → 0.56°).

</details>

<details>
<summary><strong>Why does a 30 ms delay cause a 2.64° error?</strong></summary>

**The arm trails the plan by speed × delay.** The base joint peaks at 1.54 rad/s, and 1.54 × 0.03 s = 0.046 rad = 2.64°.

</details>

<details>
<summary><strong>Do sparse waypoints just make the motion less smooth?</strong></summary>

**They make it wrong.** The controller faithfully follows straight lines between the waypoints and cuts the planned curve's corners: 0.84° at one waypoint every 200 ms. The miss grows roughly with the square of the spacing.

</details>

<details>
<summary><strong>Can higher feedback gains fix latency?</strong></summary>

**No.** The controller tracks a reference that is already late, so even perfect tracking is behind the plan. Sending the reference early (latency compensation) is what helps.

</details>

## Exercises

1. **Controller mode mismatch.** A position-control interface receives a trajectory with 500 waypoints evenly spaced in time at 1 ms apart. A velocity-control interface receives the same trajectory. Describe what each controller does between waypoints. Which interface is more sensitive to gaps in the trajectory, and why? What happens to a velocity-controlled robot if the trajectory publisher stops sending commands mid-motion?

2. **Feedforward contribution.** Section 4 describes feedforward as using planned velocity/acceleration to reduce tracking error proactively. Write a one-paragraph explanation of why feedforward helps specifically at the start of a fast motion segment — where feedback (which reacts to error) is least helpful. What would you observe in the joint position error plot if feedforward were disabled on a trajectory with a high initial acceleration?

3. **Sparse waypoints and interpolation artifacts.** (Check your estimate with `demos/10_tracking_controller.py --waypoint-dt 0.1`.) Section 5 lists "discrete waypoints too sparse" as a failure mode. Suppose a controller linearly interpolates between waypoints 100 ms apart, but the planned trajectory has a smooth curve that deviates significantly from linear over that interval. Estimate (geometrically) the maximum position error this introduces as a function of path curvature and waypoint spacing. What waypoint spacing would keep this error below 1 mm for a typical industrial arm move?

## Further reading

- K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017,
  chapter 11 (feedback and feedforward control, computed torque).
- B. Siciliano, L. Sciavicco, L. Villani and G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer, 2009,
  chapter 8 (motion control).
- The ros2_controllers documentation for `joint_trajectory_controller` (how points are interpolated).

---

**Previous:** [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md) · **Next:** the main path ends here. Optional, if you want more (none of it is needed): [11 Constrained and Cartesian motion](11_constrained_motion.md), the [capstone](capstone.md) (one pick-and-place task that uses every chapter) and the appendices [A1 Trajectory Optimization (CHOMP)](A1_ceres_and_trajectory_optimization.md), [A2 Seidel and Linear Programming](A2_seidel_and_linear_programming.md), [A3 Nearest Neighbours](A3_nearest_neighbours.md) and [A4 From This Course to MoveIt 2](A4_moveit_bridge.md). Or go back to the [course map](../README.md#course-map).
