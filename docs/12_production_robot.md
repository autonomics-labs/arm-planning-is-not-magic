# From This Course to a Production Robot

> Every function you wrote in this course has a counterpart in a production stack. This chapter is the map: where
> each one lives in MoveIt 2, ros2_control and an industrial controller, what is different there, and one plan
> followed all the way to the controller's input.

This is the last chapter of the main path. It needs no ROS: nothing in the course or its tests does. It names the
production pieces, cites their documentation, and reports what MoveIt 2 did with demo 00's problem, measured. It is
not a ROS tutorial. [Chapter 11](11_constrained_motion.md) is optional; read it before or after this one.

## At a glance

- **Map** each idea you built (C-space, FK and the Jacobian, IK, collision checking, sampling planners, smoothing,
  timing, execution, singularities) to the production component that does it, and say what differs.
- **Trace** demo 00's plan through MoveIt 2's pipeline to the message a `joint_trajectory_controller` receives.
- **Predict** what a production stack does with the same problem: which settings don't carry over one to one, why a
  returned path can still clip an obstacle, and what an industrial controller adds on top.
- **Time:** ~30 min reading + optional ~20 min with Docker. **Prerequisites:** [10 Controllers and
  execution](10_controllers_and_execution.md).

---

## 1. What You Wrote, and Where It Lives in Production

A MoveIt 2 setup for a robot is a "MoveIt config" package: the URDF, plus an SRDF and a few YAML files. Universal
Robots ships one for the UR5 (`ur_moveit_config`). Below it, ros2_control runs the controller; below that sits the
robot's own controller.

| Course idea (chapter) | What you wrote | Where it lives in production | What differs |
|---|---|---|---|
| Configuration space (01) | `arm_hits_circle`; `JointStateSpace` | MoveIt's `RobotState` and its `JointModelGroup`: `setToRandomPositions`, `satisfiesBounds`, `enforceBounds` | The same idea. Limits come from the URDF and `joint_limits.yaml`, the group from the SRDF |
| FK and the Jacobian (02) | `geometric_jacobian` | `RobotState::getGlobalLinkTransform`, `RobotState::getJacobian` | Nothing important: the same chain, in C++ |
| IK (03) | `select_ik_solution`; `URKinematics` (closed form) | A kinematics plugin in `kinematics.yaml`: **KDL** by default (UR's config uses it), or TRAC-IK, pick_ik, IKFast | KDL is numeric: it returns one answer near a seed, not all eight branches. IKFast generates closed-form C++ like chapter 03's solver |
| Collision checking (04) | `capsule_hits_sphere`; capsules in `ShapeCollisionManager` | MoveIt's `PlanningScene` (`checkCollision`, `checkSelfCollision`, an `AllowedCollisionMatrix`), with **FCL** on each link's collision mesh | Meshes, not capsules. The pairs never checked are sampled by the Setup Assistant, not worked out exactly |
| Edge resolution (04, 05) | `edge_step` | OMPL's `longest_valid_segment_fraction` in `ompl_planning.yaml` | **A different unit** (section 3). MoveIt's default OMPL + FCL pipeline has no continuous checking either (its Bullet backend can check continuously between two states, but planning doesn't use it) |
| Sampling planning (05) | `nearest`, `steer`; `planners/scratch.py` | MoveIt's OMPL pipeline: the `ompl_interface/OMPLPlanner` plugin, a `planner_id` per request, `planner_configs` (`range` = step size, `goal_bias`) | OMPL picks the nearest-neighbour structure (GNAT, [A3](A3_nearest_neighbours.md)) and simplifies the path afterwards ([06](06_path_smoothing.md)'s job) |
| Time parameterization (07, 08) | `rest_to_rest_duration`, `slowest_speed_on_circle`; TOPP-RA | The response adapter `AddTimeOptimalParameterization`: **TOTG** (Kunz & Stilman 2012), the only option MoveIt offers | A different algorithm for the same job, and its waypoints may leave the original path slightly. Limits are scaled per request (`max_velocity_scaling_factor`, `max_acceleration_scaling_factor`) |
| Jerk limits (09) | `jerk_limited_ramp_time`; Ruckig | The response adapter `AddRuckigTrajectorySmoothing`, after TOTG | Not in the default list: add it. A joint with no jerk limit in `joint_limits.yaml` gets a default, with a warning |
| Execution (10) | `control_torque`, `delay_error`; demo 10's controller | ros2_control's **`joint_trajectory_controller`** (JTC), sent a `FollowJointTrajectory` goal by `moveit_simple_controller_manager` | The JTC interpolates between your points, and how depends on the fields you send (section 2). On a UR, the robot can run slower than planned (section 5) |
| Singularities (02, 03) | `geometric_jacobian`; damped least squares | The robot's own controller: UR's singularity limits and its protective stop C154, "position in singularity" | The controller refuses or stops near a singularity; it doesn't damp (section 5) |

*What to notice: the stages are the ones you wrote, in the same order. MoveIt plans first and times afterwards, as
chapters 05–09 do, and each stage is a plugin chosen in YAML.*

---

## 2. Demo 00's Plan, Traced to the Controller

Follow one plan, demo 00's, from the request to what the controller consumes. On the left, MoveIt 2's default
pipeline (the adapter names are those in MoveIt 2's own `ompl_planning.yaml` defaults, which `tools/moveit_export.py`
writes too). On the right, the course's version of the same step.

1. **The request.** A `MotionPlanRequest`: the planning group, the start state, a joint-space goal, a `planner_id`
   (RRT-Connect here), and the two scaling factors. *Course:* `Q_START`, `Q_GOAL` and `OMPLPlanner(..., "RRT-Connect")`.
2. **Request adapters**, in order: `ResolveConstraintFrames`, `ValidateWorkspaceBounds`, `CheckStartStateBounds`,
   `CheckStartStateCollision`. The last one refuses a start that touches the scene (section 4: it does, for the slab's
   old position). *Course:* demo 00's `assert not robot.in_collision(Q_START)`.
3. **Planning.** OMPL's RRT-Connect, every edge checked at `longest_valid_segment_fraction`, then OMPL's path
   simplification. *Course:* the same OMPL planner, then `smooth_path` (chapter 06).
4. **Response adapters**, in order: `AddTimeOptimalParameterization` (TOTG), `AddRuckigTrajectorySmoothing` if you
   added it, `ValidateSolution` (re-checks the **waypoints** only), `DisplayMotionPath`. *Course:*
   `ToppraTimeParameterizer` (chapter 08), and no Ruckig unless you choose chapter 09's.
5. **Execution.** `moveit_simple_controller_manager` sends the trajectory as a `FollowJointTrajectory` goal. The
   controller receives a `trajectory_msgs/JointTrajectory`: `joint_names`, and `points`, each with `positions`,
   `velocities`, `accelerations` and `time_from_start`. *Course:* chapter 10's `save_joint_trajectory` writes exactly
   these fields.
6. **Interpolation.** The JTC fills in between your points at its own rate. Its spline is **linear** if a point has
   only positions, **cubic** if it also has velocities, and **quintic** if it also has accelerations. Send all three,
   as chapter 10 says, and it follows the curve the parameterizer planned.

Run the course's side of it yourself (**Run it** below): demo 00's RRT-Connect path (229 raw waypoints with OMPL
2.0.1 on macOS arm64), smoothed to 100, timed by TOPP-RA to 100 points over about 3.5–6.5 s (the shortcutting
samples at random, so each run differs), written as a `JointTrajectory`. That file is the controller's input.

---

## 3. Two Settings That Don't Translate One to One

**Edge resolution.** In the course, `OMPLPlanner(edge_step=0.05)` asks OMPL to check every edge at least every 0.05 rad.
OMPL takes that as a *fraction* of the state space's extent. The course's state space measures straight-line
(Euclidean) distance, so its extent is the diagonal of the joint box: 28.8 rad for the UR5.

MoveIt uses OMPL's same knob, `longest_valid_segment_fraction`, but defines both quantities differently:
- **Distance** is the **sum** of the joint moves, |Δq₁| + … + |Δq₆|.
- **Extent** is the **sum** of the joint ranges: 69.1 rad for UR's UR5 (five joints of ±2π, the elbow ±π).

So the same 0.05 rad is a fraction of 0.05 / 69.1 = 0.00072 in MoveIt. Divide by the course's 28.8 instead (0.0017),
and MoveIt checks every 0.12 rad of summed joint motion. That is **up to 2.4 times** more coarsely than you meant: for
a move of one joint, the sum equals the straight-line length. For an equal move of all six joints, the sum is
√6 ≈ 2.45 times the straight-line length, so it comes out about as fine as the course. The exported 0.00072 checks
every 0.02–0.05 rad of straight-line motion: never coarser than the course.

**Step size.** OMPL's `range` is the longest step a tree may take. The course measures it with the Euclidean distance,
MoveIt with the sum. The same number is therefore a somewhat shorter step in MoveIt. The exporter copies the
**from-scratch planners'** step (2.5 rad) and goal bias (0.2 for RRT, 0.25 for RRT\*), and says so in a comment. The
course's `OMPLPlanner` keeps OMPL's own defaults instead (range 0.2 × the extent, RRT goal bias 0.05), except for RRT\*
(range 1.0, goal bias 0.2), so demo 05's OMPL runs use different values.

**Everything else is direct.** The obstacles keep their shapes and positions: the course's base frame is UR's
`base_link`, and forward kinematics agree to 1.7 mm, the course URDF's known lateral offset
([02](02_forward_kinematics.md)). The limits keep their values, but must be written as floats: ROS 2 parameters are
typed, and MoveIt refuses to start on an integer `max_velocity` ("expected [double] got [integer]").

---

## 4. What MoveIt 2 Did With Demo 00

Measured on 2026-12-07 with MoveIt 2.12.4 (ROS 2 Jazzy, `ur_moveit_config` 3.10.0, `ur_description` 3.6.1), headless,
on UR's own UR5 meshes. The inputs were the files `tools/moveit_export.py` writes, unchanged. The commands are in
**Run it** below.

**Same verdicts on the same poses.** The course's capsules and joint housings enclose UR's collision meshes (#86), so
the two worlds agree where it matters:

| Case | Course (capsules) | MoveIt (UR's meshes) |
|---|---|---|
| demo 00 as shipped | start valid, goal valid | start valid, goal valid |
| slab 5 cm closer (y = 0.22, the course's old scene) | start **in collision** | start **in collision** (`CheckStartStateCollision`) |
| 2,000 random poses, free of self-collision in both | 142 + 26 in contact | 142 in contact |
| ... contacts one side misses | course misses **0** | MoveIt is less conservative on 26 |

The course says "in collision" a little more often (26 of 1,264 poses). That is the margin a capsule carries around
a mesh, and it is the safe direction. It also reports more self-collisions (736 against 500 of the 2,000), for two
reasons: the capsules' margin, and MoveIt skipping every pair its Setup Assistant never saw touch in its samples.

**Planning (RRT-Connect, 20 runs).** All 20 runs return a plan, each in about 0.1 s (0.06–0.10 s where we timed
it). After TOTG and Ruckig, a trajectory takes **3.4–6.0 s** (median 4.25 s). The course's demo 00 (OMPL
RRT-Connect, shortcutting, TOPP-RA, same velocity and acceleration limits, no jerk limit) takes 3.4–6.5 s (median
5.3 s, 20 runs) on the same scene. MoveIt's RRT\* found no path within 5 s in 2 of 2 runs: the single-tree weakness
from [05](05_sampling_based_planning.md).

**MoveIt checks the waypoints, not the motion.** All 20 plans were re-checked every 0.01 rad with MoveIt's own
checker, and **3 of them clip an obstacle** between waypoints. Two things combine:
- **Coarse edges.** Without timing (raw OMPL paths), 4 of 20 clip at 0.05 rad. The meshes carry no margin, so a
  sample 0.05 rad away can be clear while the motion between touches.
- **Timing bends the path.** TOTG rounds the corners after the edges were checked, and `ValidateSolution`, the last
  step, re-checks only the waypoints.

This is chapter 04's lesson inside a production stack: resolution is a choice, not a guarantee.

---

## 5. On the Robot: What the Industrial Controller Adds

Below ros2_control sits the robot's own controller, and it has the last word. Chapter 10 §6 covered how setpoints
reach it (UR `servoj`, KUKA RSI, ABB EGM) and why it wants a smooth, fixed-rate stream. Three more things matter, here
for a Universal Robots arm:

- **It may run slower than you planned.** The teach pendant's speed slider below 100 %, a safety limit scaling the
  motion down, or a protective stop all slow the real arm. A plain JTC would keep its own clock and fall behind the
  plan ("significant path deviation", in UR's words). UR's driver therefore advances the trajectory by the robot's
  reported speed scaling each step: at 50 %, half a step. UR has deprecated its own scaled controller now that the
  upstream JTC supports speed scaling, and it will be removed in ROS 2 Lyrical Luth.
- **It treats singularities as limits, not as a damping problem.** UR names three places: outside the reach sphere,
  the column directly above and below the base, and wrist 2 at 0° or 180°, in the plane of the shoulder, elbow and
  wrist 1. Near one, a Cartesian move can stop or speed up suddenly, and the controller may issue protective stop
  **C154, "position in singularity"**. UR's advice is chapter 03's: where you can, use a joint move (`MoveJ` with "Use
  joint angles"), which needs no IK.
- **It stops when the plan can't be followed.** A protective stop is "issued when the controller detects that the
  planned trajectory cannot be followed"; the arm decelerates along its path and keeps motor power. Among the codes:
  **C153/C159, position deviates from path**, the tracking error of chapter 10; C150, close to a joint limit; and
  C157/C158, a collision detected by a joint.

---

## 6. What the Course Simplified on Purpose

Each simplification keeps one idea visible. None of them is wrong, but a production stack doesn't make them:

- **Capsules instead of meshes**, so a distance has a short exact formula (chapter 04). Production checks meshes, or
  convex pieces of them, with FCL.
- **One arm, with closed-form IK** (chapter 03). A KDL-style numeric solver works on any chain but returns one answer
  per seed.
- **A static scene, known in advance.** Production fills the planning scene from sensors and updates it while the
  arm moves.
- **Joint-space goals.** Most of the course's goals are configurations; production requests are often a pose or a
  constraint, which IK turns into configurations first ([11](11_constrained_motion.md) for constrained motion).
- **Plan once, then execute.** Production replans, and servos the tool in real time for contact or tracking tasks.
- **A simulated motor** (chapter 10), with a 10 % wrong model on purpose. A real arm adds gear friction, flexible
  joints, payload changes and a safety system that can stop it.
- **Python, offline.** The same ideas run in C++ in a real-time loop.

---

## Run it

**ROS-free (any machine).** Export demo 00's problem for MoveIt:

```bash
python tools/moveit_export.py              # writes moveit_export/: demo00.scene, joint_limits.yaml, ompl_planning.yaml
```

Then trace demo 00's plan to the controller's input (section 2), also without ROS:

```python
import importlib

from core.path_smoothing import smooth_path
from core.robot_model import robot_model
from core.state_space import JointStateSpace
from parameterization import ToppraTimeParameterizer
from parameterization.trajectory_export import save_joint_trajectory
from planners import OMPLPlanner

demo = importlib.import_module("demos.00_start_here")          # demo 00's start, goal, scene and limits
robot = robot_model("ur5")
demo.SCENE.scaled(demo.fit_scale(robot)).apply_collision(robot)
raw = OMPLPlanner(JointStateSpace(robot), "RRT-Connect", seed=1).plan(demo.Q_START, demo.Q_GOAL, timeout=20.0)
path = smooth_path(raw, collision_check=robot.in_collision, shortcut_iterations=150, joint_limits=robot.joint_limits())
t, q, qd, qdd = ToppraTimeParameterizer(demo.UR5_VEL_LIMITS, demo.UR5_ACC_LIMITS).compute(path, derivatives=True)
save_joint_trajectory("demo00_plan.json", t, q, qd, qdd, joint_names=[j.name for j in robot.kinematics.joints])
print(f"raw {len(raw)} waypoints -> smoothed {len(path)} -> {len(t)} timed points over {t[-1]:.2f} s")
```

**Optional: plan it in MoveIt 2** (Docker; the image is about 3.3 GB). `tools/moveit_check/` holds a Dockerfile (ROS 2
Jazzy, MoveIt 2 and UR's UR5 packages) and a headless script. The script loads UR's UR5 with the exported files, reports
whether the start and goal are valid, plans a few times, and re-checks every plan every 0.01 rad:

```bash
docker build -t course-moveit tools/moveit_check
docker run --rm -v "$PWD":/work -w /work course-moveit python3 tools/moveit_check/moveit_check.py --runs 5
```

**With RViz instead** (a ROS 2 Jazzy machine with `ur_moveit_config`; not run for this chapter, so follow
[UR's `ur_moveit_config` page](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_moveit_config/doc/index.html)
for the exact launch commands): start UR's driver with mock hardware, then
`ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5 launch_rviz:=true`. In RViz, **Scene Objects → Import**
loads `moveit_export/demo00.scene`; set the start and goal to demo 00's joint values and plan.

> [!TIP]
> **Break it.** Change one thing, predict, then run. The first needs no ROS; the others run the optional Docker check.
>
> 1. **Change:** open the `demo00_plan.json` the trace wrote, and delete every point's `"accelerations"` list.
>    **Predict:** which spline would a JTC now use between the points, and what happens to the acceleration at each
>    point? **You should see**, by section 2's rule: cubic splines, so the velocity stays continuous but the
>    acceleration jumps at every point, the jerk chapter 09 warned about.
> 2. **Change:** in `moveit_export/ompl_planning.yaml`, set `longest_valid_segment_fraction: 0.001736`: the course's
>    0.05 rad divided by the course's 28.8 instead of MoveIt's 69.1, the mistake section 3 warns about (0.12 rad of
>    summed joint motion in MoveIt). Also delete the two `Add…` response adapters, so you see the raw OMPL paths, and
>    run with `--runs 20`. **Predict:** how many of 20 paths clip an obstacle? **You should see** about half of them (11
>    of 20 in our run), against about 4 of 20 at the exported 0.00072.
> 3. **Change:** move the slab back to the course's old scene: in `moveit_export/demo00.scene`, change the slab's
>    centre `0.24 0.27 0.4` to `0.24 0.22 0.4`. **Predict:** does MoveIt agree with the course that the start pose now
>    touches it? **You should see** `start IN COLLISION; goal valid`, the same verdict as the course's checker.
> 4. **Change:** write `max_velocity: 2` instead of `2.0` for one joint in `joint_limits.yaml`. **Predict:** does a
>    missing `.0` matter? **You should see** MoveIt refuse to start: `parameter
>    'robot_description_planning.joint_limits.shoulder_pan_joint.max_velocity' has invalid type: expected [double]
>    got [integer]`.

## Check yourself

There is no auto-checked exercise for this chapter. `python -m pytest tests/test_moveit_export.py` checks the
exporter without ROS. It parses every file the exporter writes with a reader built from MoveIt's grammar, and checks
the reader against MoveIt's own test file.

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Your file has positions, velocities and accelerations. Which spline does the JTC use, and why does it matter?</strong></summary>

**Quintic.** With all three fields, the JTC's spline matches position, velocity and acceleration at every point, so
the arm follows the curve the parameterizer planned. With positions only it would interpolate linearly, and the
velocity would jump at every point.

</details>

<details>
<summary><strong>Why can't you copy the course's edge step into MoveIt as a fraction of the course's extent?</strong></summary>

**Because MoveIt measures both the distance and the extent as sums over the joints.** Its extent for the UR5 is
69.1 rad, against the 28.8 rad diagonal the course's OMPL planner uses. The same fraction would check edges up to
2.4 times more coarsely than intended (for a move of one joint; about as finely for an equal move of all six).

</details>

<details>
<summary><strong>MoveIt's last step is called ValidateSolution. Why can a returned path still clip an obstacle?</strong></summary>

**It re-checks the trajectory's waypoints, not the motion between them.** The edges were checked at the planning
resolution, then time parameterization rounded the corners. Nothing checks the final curve continuously, in MoveIt's
default pipeline or in this course.

</details>

<details>
<summary><strong>A UR arm stops with C154 halfway along a straight-line tool move. What happened, and what would you change?</strong></summary>

**It reached a singularity** (chapter 02): a Cartesian move needs IK at every step, and near a singular pose the joint
speeds it needs grow without bound. Move in joint space instead (`MoveJ` with joint angles, or a joint-space plan as in
this course), or lay out the task so the tool path keeps away from the three singular regions.

</details>

<details>
<summary><strong>Why does the course call 26 poses "in collision" that MoveIt calls free, and is that a bug?</strong></summary>

**No, it's the margin.** Each capsule is a little fatter than the mesh it encloses, so near an obstacle it touches
first. A model that is never thinner than the real arm can only err in this direction. The opposite error, a model
thinner than the arm, was the bug fixed in #86.

</details>

## Exercises

1. **A second scene.** Build a `Scene` with a cylinder (a pole beside the arm), export it with
   `moveit_export.scene_text`, and check in MoveIt that the pole sits where you put it. Then find a pose that the
   course and MoveIt both call "in collision". (MoveIt reads a cylinder's line as radius, then height.)
2. **Name the knobs.** In `moveit_export/ompl_planning.yaml`, find the line that controls each of these, and give
   the chapter that taught it: how far a tree extends per step; how finely an edge is checked; what happens to the
   path after planning, in which order.
3. **Make MoveIt safer.** Using **Break it 2**'s setup, find the largest `longest_valid_segment_fraction` for which
   none of 20 raw paths clips an obstacle. How does it compare with 0.00072, and what does it cost in planning time?

## Further reading

- MoveIt 2: the default planning pipeline,
  [`ompl_planning.yaml`](https://github.com/moveit/moveit2/blob/jazzy/moveit_configs_utils/default_configs/ompl_planning.yaml)
  (the adapters in section 2);
  [RobotState](https://moveit.picknik.ai/main/doc/examples/robot_model_and_robot_state/robot_model_and_robot_state_tutorial.html)
  and [PlanningScene](https://moveit.picknik.ai/main/doc/examples/planning_scene/planning_scene_tutorial.html);
  [kinematics configuration](https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html)
  (KDL), [TRAC-IK](https://moveit.picknik.ai/main/doc/how_to_guides/trac_ik/trac_ik_tutorial.html),
  [pick_ik](https://moveit.picknik.ai/main/doc/how_to_guides/pick_ik/pick_ik_tutorial.html) and
  [IKFast](https://moveit.picknik.ai/main/doc/examples/ikfast/ikfast_tutorial.html);
  the [OMPL interface](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html);
  [time parameterization](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html)
  (TOTG, Ruckig smoothing);
  [controller configuration](https://moveit.picknik.ai/main/doc/examples/controller_configuration/controller_configuration_tutorial.html);
  the [Setup Assistant](https://moveit.picknik.ai/main/doc/examples/setup_assistant/setup_assistant_tutorial.html),
  which samples the collision pairs to disable.
- ros2_control: [`joint_trajectory_controller`](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)
  and [its trajectory interpolation](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html).
- Universal Robots:
  [`ur_moveit_config`](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_moveit_config/doc/index.html);
  [`ur_controllers`](https://docs.universal-robots.com/Universal_Robots_ROS_Documentation/kilted/doc/ur_robot_driver/ur_controllers/doc/index.html)
  (speed scaling);
  [What is a singularity?](https://www.universal-robots.com/articles/ur/application-installation/what-is-a-singularity/);
  [Understanding protective stops](https://www.universal-robots.com/articles/ur/robot-care-maintenance/understanding-protective-stops/).
- Kunz & Stilman, *Time-Optimal Trajectory Generation for Path Following with Bounded Acceleration and Velocity*
  (RSS 2012): TOTG, MoveIt's timing step, next to this course's TOPP-RA.

---

**Previous:** [10 Controllers and execution](10_controllers_and_execution.md) · **Next:** the main path ends here.
Optional, if you want more: [11 Constrained motion](11_constrained_motion.md), the [capstone](capstone.md), the
appendices, or [back to the course map](../README.md#course-map).
