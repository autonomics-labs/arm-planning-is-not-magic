# From This Course to MoveIt 2

> Everything you built by hand in this course has a name and a config key in MoveIt 2. This appendix is the map,
> plus a way to plan demo 00's exact problem on both sides and compare.

This appendix is optional, and so is ROS: nothing in the course or its tests needs ROS 2. It maps each idea and file
of the course to its MoveIt 2 / OMPL / ros2_control counterpart. It exports demo 00's problem as MoveIt config files.
And it reports what MoveIt 2 did with them, measured, including where the two worlds differ.

## At a glance

- **Map** each course idea (C-space, capsules, edge resolution, RRT-Connect, TOPP-RA, Ruckig, the tracking
  controller) to the MoveIt 2 file and key that configures it.
- **Export** demo 00's obstacles, limits and planner settings with `tools/moveit_export.py`, and explain the two
  settings that don't translate one to one.
- **Predict** how MoveIt behaves on the same problem: which start poses it rejects, and why its default checks can
  still return a path that clips an obstacle.
- **Time:** ~15 min reading + optional ~20 min with Docker. **Prerequisites:** [04](04_collision_checking.md),
  [05](05_sampling_based_planning.md), [08](08_toppra.md).

---

## 1. The Same Pipeline, Spread Over Five Files

A MoveIt 2 setup for a robot is a "MoveIt config" package: the URDF, plus an SRDF and four YAML files. Universal Robots
ships one for the UR5 (`ur_moveit_config`). Each file holds a step you wrote in this course:

| Course idea (chapter) | Course file | MoveIt 2 / OMPL / ros2_control | Configured in |
|---|---|---|---|
| Robot model, FK (02) | `robots/ur5/ur5.urdf`, `URDFKinematics` | `robot_description` (URDF); `RobotState` transforms | URDF |
| Joint limits, C-space (01) | `JointStateSpace` | joint model group + limits | SRDF `<group>`, `joint_limits.yaml` |
| IK (03) | `URKinematics` (analytic) | kinematics plugin (KDL by default) | `kinematics.yaml` |
| Capsules + joint housings (04) | `ShapeCollisionManager` | FCL (default) on each link's `<collision>` mesh | URDF, planning scene |
| Skipped self-collision pairs (04) | `self_collision_pairs` (always-touching pairs, worked out exactly) | `<disable_collisions>` from the Setup Assistant (sampled: 10,000 poses by default) | SRDF |
| Obstacles (00, 04) | `visualization/scene.py` `Scene` | `CollisionObject`s in the planning scene; `.scene` text files | runtime, `.scene` |
| Edge resolution, tunnelling (04, 05) | `edge_step` (0.05 rad in `OMPLPlanner`) | `longest_valid_segment_fraction` (or `maximum_waypoint_distance`); MoveIt's default OMPL + FCL pipeline has no continuous checking either (its Bullet backend can check continuously between two states, but planning doesn't use it) | `ompl_planning.yaml` |
| RRT, RRT-Connect, RRT\*, PRM (05) | `planners/scratch.py` (the exported step and goal bias), `planners/ompl.py` | OMPL `planner_configs` (`range` = step size, `goal_bias`); `planner_id` per request | `ompl_planning.yaml` |
| Nearest neighbours ([A3](A3_nearest_neighbours.md)) | `Tree.nearest` (brute force) | OMPL's GNAT, nothing to set | — |
| Shortcutting (06) | `core/path_smoothing.py` | OMPL's path simplification, after planning | pipeline |
| Time-optimal timing (07, 08) | `ToppraTimeParameterizer` (TOPP-RA) | `AddTimeOptimalParameterization`: TOTG (Kunz & Stilman 2012), **a different algorithm** for the same job | `response_adapters` |
| Jerk limits (09) | `RuckigTimeParameterizer` | `AddRuckigTrajectorySmoothing`, after TOTG; jerk from `joint_limits.yaml` | `response_adapters` |
| Tracking controller (10) | `demos/10_tracking_controller.py` | ros2_control `JointTrajectoryController`, via the `FollowJointTrajectory` action | `moveit_controllers.yaml` |
| 3D view | `MeshcatVisualizer` | RViz's MotionPlanning panel | — |

*What to notice: the course's shapes are MoveIt's names too. The planner, the collision model and the timing step
are separate plugins, chosen in YAML, and MoveIt plans first and times afterwards, exactly as chapters 05–09 do.*

---

## 2. Two Settings That Don't Translate One to One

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

## 3. What MoveIt 2 Did With Demo 00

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
it). After TOTG and Ruckig, a trajectory takes **3.4–6.0 s** (median 4.25 s). The course's demo 00 (OMPL RRT-Connect, shortcutting, TOPP-RA, same velocity and
acceleration limits, no jerk limit) takes 3.4–6.5 s (median 5.3 s, 20 runs) on the same scene. MoveIt's RRT\* found no path within 5 s in
2 of 2 runs: the single-tree weakness from [05](05_sampling_based_planning.md).

**MoveIt checks the waypoints, not the motion.** All 20 plans were re-checked every 0.01 rad with MoveIt's own
checker, and **3 of them clip an obstacle** between waypoints. Two things combine:
- **Coarse edges.** Without timing (raw OMPL paths), 4 of 20 clip at 0.05 rad. The meshes carry no margin, so a
  sample 0.05 rad away can be clear while the motion between touches.
- **Timing bends the path.** TOTG rounds the corners after the edges were checked, and `ValidateSolution`, the last
  step, re-checks only the waypoints.

This is chapter 04's lesson inside a production stack: resolution is a choice, not a guarantee.

---

## 4. Takeaway

- MoveIt 2 is the course's pipeline with each stage behind a plugin and a YAML key. The concepts carry over unchanged;
  the units sometimes don't (edge resolution, step size).
- A correct comparison needs the same scene, the same limits, and two collision models that both enclose the real
  arm. The exporter gives you the first two; #86 gave the course the third.
- Neither this course nor MoveIt's default pipeline checks motion continuously. MoveIt's defaults trust the edge
  resolution and re-check only waypoints, so a returned path can still clip an obstacle. Choose the resolution for your obstacles, then check what you execute.

---

## Run it

**ROS-free (any machine).** Export demo 00's problem:

```bash
python tools/moveit_export.py              # writes moveit_export/: demo00.scene, joint_limits.yaml, ompl_planning.yaml
```

**Optional: plan it in MoveIt 2** (Docker; the image is about 3.3 GB). `tools/moveit_check/` holds a Dockerfile (ROS 2
Jazzy, MoveIt 2 and UR's UR5 packages) and a headless script. The script loads UR's UR5 with the exported files, reports
whether the start and goal are valid, plans a few times, and re-checks every plan every 0.01 rad:

```bash
docker build -t course-moveit tools/moveit_check
docker run --rm -v "$PWD":/work -w /work course-moveit python3 tools/moveit_check/moveit_check.py --runs 5
```

**With RViz instead** (a ROS 2 Jazzy machine with `ur_moveit_config`; not run for this appendix, so follow
[UR's `ur_moveit_config` page](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_moveit_config/doc/index.html)
for the exact launch commands): start UR's driver with mock hardware, then
`ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur5 launch_rviz:=true`. In RViz, **Scene Objects → Import**
loads `moveit_export/demo00.scene`; set the start and goal to demo 00's joint values and plan.

> [!TIP]
> **Break it.** These run the optional Docker check. Change one thing, predict, then run.
>
> 1. **Change:** in `moveit_export/ompl_planning.yaml`, set `longest_valid_segment_fraction: 0.001736`: the course's
>    0.05 rad divided by the course's 28.8 instead of MoveIt's 69.1, the mistake §2 warns about (0.12 rad of summed
>    joint motion in MoveIt). Also delete the two `Add…` response adapters, so you see the raw OMPL paths, and run with
>    `--runs 20`. **Predict:** how many of 20 paths clip an obstacle? **You should see** about half of them (11 of 20
>    in our run), against about 4 of 20 at the exported 0.00072.
> 2. **Change:** move the slab back to the course's old scene: in `moveit_export/demo00.scene`, change the slab's
>    centre `0.24 0.27 0.4` to `0.24 0.22 0.4`. **Predict:** does MoveIt agree with the course that the start pose now
>    touches it? **You should see** `start IN COLLISION; goal valid`, the same verdict as the course's checker.
> 3. **Change:** write `max_velocity: 2` instead of `2.0` for one joint in `joint_limits.yaml`. **Predict:** does a
>    missing `.0` matter? **You should see** MoveIt refuse to start: `parameter
>    'robot_description_planning.joint_limits.shoulder_pan_joint.max_velocity' has invalid type: expected [double]
>    got [integer]`.

## Check yourself

There is no auto-checked exercise for the appendices. `python -m pytest tests/test_moveit_export.py` checks the
exporter without ROS. It parses every file the exporter writes with a reader built from MoveIt's grammar, and checks
the reader against MoveIt's own test file.

## Check your understanding

Answer each question in your head first, then open it.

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
3. **Make MoveIt safer.** Using **Break it 1**'s setup, find the largest `longest_valid_segment_fraction` for which
   none of 20 raw paths clips an obstacle. How does it compare with 0.00072, and what does it cost in planning time?

## Further reading

- MoveIt 2: [OMPL interface](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html)
  (planner configs, `longest_valid_segment_fraction`) and
  [time parameterization](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html)
  (TOTG, Ruckig smoothing).
- MoveIt 2: [Setup Assistant](https://moveit.picknik.ai/main/doc/examples/setup_assistant/setup_assistant_tutorial.html),
  which samples the collision pairs to disable, and
  [controller configuration](https://moveit.picknik.ai/main/doc/examples/controller_configuration/controller_configuration_tutorial.html).
- Universal Robots: [`ur_moveit_config`](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_moveit_config/doc/index.html),
  the UR5's MoveIt config used here.
- Kunz & Stilman, *Time-Optimal Trajectory Generation for Path Following with Bounded Acceleration and Velocity*
  (RSS 2012): TOTG, MoveIt's default timing step, next to this course's TOPP-RA.

---

**Previous:** [A3 Nearest Neighbours](A3_nearest_neighbours.md) · **Next:** [Back to the course map](../README.md#course-map)
