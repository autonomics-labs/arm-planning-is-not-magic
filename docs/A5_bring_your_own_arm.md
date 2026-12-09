# A5 — Bring your own arm: the SO-101

The planner needs joint limits, forward kinematics and a collision test. It doesn't need the arm to look like a
UR5. This optional appendix follows a five-joint desktop arm through the same stack, down to the position targets
its driver accepts.

- **Time:** ~40 min, including the notebook and exercise. Outside the main path and its time estimate.
- **Prerequisites:** [02 FK and Jacobians](02_forward_kinematics.md), [04 collision checking](04_collision_checking.md),
  [08 TOPP-RA](08_toppra.md), [10 execution](10_controllers_and_execution.md) and [12 production](12_production_robot.md).
- **Run it:** from a repository checkout with the Quickstart dependencies, run
  `jupyter notebook notebooks/A5_bring_your_own_arm.ipynb`.
  [Read the executed notebook](notebooks/A5_bring_your_own_arm.md).
- **Practise:** edit `exercises/a5_bring_your_own_arm.py`, then `python -m exercises check A5`.

## 1. What the URDF must say

For this loader, pick one serial chain of **revolute joints**, each with an axis, origin and lower/upper position
limits, from the root to a named tool link. Fixed joints fold into the transforms. A branch isn't another arm joint.
The SO-101 has five arm joints; its moving jaw is a side branch, excluded from this chain.

```python
import numpy as np
from core.robot_model import OTHER_ARMS, robot_model

r = robot_model("so101")
urdf, tip = OTHER_ARMS["so101"]
print(urdf.name, tip)
print([j.name for j in r.kinematics.joints])
print(list(r.kinematics.link_transforms(np.zeros(r.dof()))))
```

The joint order is `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, from `base_link` to
`gripper_frame_link`. Use these names when exporting; a driver's motor enumeration needn't have this order.
`OTHER_ARMS` supplies the URDF and tip. `ROBOTS` remains the UR-family demos' list: their scenes and exact IK assume
that family. For a local URDF, the underlying constructor is `URDFRobotModel(urdf_path=..., tip_link=...)`.

The shipped model comes from [TheRobotStudio/SO-ARM100 at 141aea7](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101),
using `so101_new_calib.urdf`. Its Apache-2.0 licence and the changes are recorded in `robots/so101/LICENSE` and `NOTICE`.
The display meshes are decimated; joint geometry and position limits retain the upstream values.

## 2. Fit capsules, then inspect what they cover

Chapter 04's capsule checker works on segments and radii, not triangle meshes. An offset with two or more nonzero
components gets an **L-corner**, rather than a diagonal that cuts through its bracket. This chain has twelve
capsules, two per link, from base through gripper, with radii in millimetres:

```text
72 72 · 62 62 · 55 55 · 53 53 · 54 54 · 39 39
```

Inspect them with `print(r.link_radii * 1000)` and `r.capsule_segments(q)`. To try the fitter without changing the file:

```bash
python tools/fit_capsules.py robots/so101/so101.urdf --tip gripper_frame_link
```

**The preview refits the smaller, shipped meshes.** It gives the upper arm 54 mm rather than the committed 55 mm.
The committed capsules were fitted against the full upstream meshes: **zero misses over 2,792,188 sampled points**
(vertices, face centres and edge midpoints), recorded in `NOTICE`. The shipped meshes also pass their containment
check. These are surface samples, not a proof for every point of the physical arm. `--write` refuses the committed
SO-101 URDF; `NOTICE` gives the recipe with full upstream meshes for reproducing the fit.

Self-collision excludes same-link and adjacent-link capsules. It also excludes four nonadjacent pairs that overlap
in the default pose: `(0, 4)`, `(1, 4)`, `(6, 10)`, `(7, 10)` (zero-based capsule indices). They straddle short brackets
and overlap in all 300 sampled configurations in `tests/test_so101.py`. Those samples support treating them as
structural overlap; they don't justify copying this exclusion rule blindly to another robot.

> [!WARNING]
> **Plans assume the jaw is closed, at 0 rad. The capsules do not cover an open jaw.** The measured covered range
> is −0.17 to 0 rad. At 0.5 rad, upstream mesh points protrude by about 14 mm; fully open, by about 51 mm.
> Check the opening motion separately at a clear goal before opening it. A carried object is absent from this model,
> too. The 39 mm gripper capsule also makes low table grasps conservative: a tool near 3 cm height hits the floor.

## 3. IK when there isn't a closed form

The UR arms keep their exact solver. `IKSolver(r)` chooses `NumericalIK` for this chain. Each descent evaluates
chapter 02's geometric Jacobian, forms a task error $`e`$, and takes a damped least-squares step:

```math
\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e.
```

Use a linear solve, rather than constructing the inverse. Near a singularity, a direction of the manipulability
ellipse collapses: undamped inversion asks for a huge joint step. Positive $`\lambda`$ bounds that response. The
implementation also caps the step norm at 0.5 rad, clamps every iterate to position limits and checks FK before
accepting a result (10 µm position, 0.1 mrad angle).

A general pose has six freedoms; five joints can't choose all six independently. Here the task is **position plus
the tool's approach axis**, its local z direction, leaving rotation about that axis free. The angular error is
$`z \times z_{goal}`$; the angular Jacobian is projected with $`I - z z^T`$. This gives six stored rows but at most five
independent constraints. `NumericalIK.error` and `_rows` implement that task for the exercise. The final axis check
uses the angle itself, since a cross product also vanishes for opposite axes.

The SO-101's tool point sits only 7.9 mm off the wrist-roll axis. Position therefore constrains roll weakly; two
solutions can meet the task while differing in roll. Don't require the full target rotation matrix to match.

The solver tries your `reference_q`, then 24 fixed pseudo-random starts. In the implementation's recorded trial,
unseeded IK found 188 of 200 reachable random targets (94%); seeds within 0.05 rad found 30 of 30. These are measured
examples, not success guarantees. **Not found does not mean unreachable.** A target 1 mrad inside a limit corner
can stall from 0.2 rad away. Clamping can prevent the next useful step; more damping doesn't make that a global
search. MoveIt's [TRAC-IK tutorial](https://moveit.picknik.ai/main/doc/how_to_guides/trac_ik/trac_ik_tutorial.html)
explains the same weakness of Newton methods near joint limits.

## 4. Plan, time, resample and export

These cells are also in the notebook. Both goals point down at 8 cm height. A 4 cm sphere blocks the straight
joint interpolation; reaching two valid IK solutions hasn't planned a motion between them.

```python
from core.collision_manager import ShapeCollisionManager, Sphere
from core.path_smoothing import smooth_path
from core.pose_utils import IKSolver, make_transform
from core.state_space import JointStateSpace
from parameterization import ToppraTimeParameterizer
from parameterization.trajectory_export import save_joint_trajectory
from planners.scratch import rrt_connect

r.set_collision_manager(ShapeCollisionManager(r, [Sphere([0.22, 0, 0.12], 0.04)]))
space, ik = JointStateSpace(r), IKSolver(r)
R = np.diag([1., -1., -1.])  # approach z points down; roll is unconstrained
qs = ik.solve(make_transform([0.18, -0.12, 0.08], R),
              reference_q=np.zeros(5), collision_check=r.in_collision)
assert qs is not None, "Start IK not found"
qg = ik.solve(make_transform([0.18, 0.12, 0.08], R),
              reference_q=qs, collision_check=r.in_collision)
assert qg is not None, "Goal IK not found"
assert any(not space.is_valid(x) for x in space.discretize(qs, qg, 0.01))
raw, stats = rrt_connect(space, qs, qg, seed=1)
assert raw is not None, "Planner did not find a path"
path = smooth_path(raw, collision_check=r.in_collision,
                   joint_limits=r.joint_limits(), rng=1)
vmax, amax = np.full(5, 2.), np.full(5, 1.5)  # illustrative rad/s and rad/s², not servo ratings
base = ToppraTimeParameterizer(vmax, amax)
t, q, qd, qdd = base.compute(path, derivatives=True)
print(f"{len(raw)} raw -> {len(path)} smoothed points, {t[-1]:.2f} s")
```

With the fixed seeds, this run produced 5 raw points, 100 smoothed points and about 3.18 s. Now sample the timed
curve again for a nominal 50 Hz position stream. Fourfold time stretching reduces velocity by four and acceleration
by sixteen. The new grid has intervals **at most** 20 ms and includes the last target. Recomputing with `n_samples`
evaluates the parameterizer's curve; interpolating its 100 returned positions would draw a different path.

```python
hz, slow = 50, 4.
n = int(np.ceil(t[-1] * slow * hz)) + 1
ts, pos, vel, acc = ToppraTimeParameterizer(vmax, amax, n_samples=n).compute(path, derivatives=True)
ts, vel, acc = ts * slow, vel / slow, acc / slow**2
assert np.diff(ts).max() <= 1 / hz + 1e-12
assert np.all(np.abs(vel) <= vmax) and np.all(np.abs(acc) <= amax)
assert all(space.is_valid(x) for a, b in zip(pos, pos[1:])
           for x in space.discretize(a, b, 0.01))
names = [j.name for j in r.kinematics.joints]
save_joint_trajectory("so101_plan.json", ts, pos, vel, acc, joint_names=names)
```

That yields 638 points over about 12.73 s. As in [chapter 12](12_production_robot.md), the JSON carries named joints,
positions, derivatives and times, all in **radians** and seconds. This export doesn't move a robot.

Timing can change the geometry through its fitted spline (chapter 07), so check the final samples and their edges
again, as above. The 0.01 rad checks are discrete, not continuous collision guarantees. TOPP-RA enforces dynamic
limits at its gridpoints; checks of sampled derivatives don't bound every between-sample peak. The time stretch
provides margin here; it isn't a torque or tracking model.

## 5. Position targets for the real SO-101

[Chapter 10](10_controllers_and_execution.md) distinguishes a desired trajectory from the controller following it.
The SO-101's servo position loop is already inside its motors. The driver receives **positions**, not this course's
simulated torque or the JSON's velocity and acceleration arrays.

LeRobot supplies the external driver (Apache-2.0; no driver or dependency is included here).
Its [SO follower configuration](https://github.com/huggingface/lerobot/blob/6a0137d2ef9c015466a0330c4df25464b7576a36/src/lerobot/robots/so_follower/config_so_follower.py)
has `use_degrees`; set it explicitly to `True`. Its
[position interface](https://github.com/huggingface/lerobot/blob/6a0137d2ef9c015466a0330c4df25464b7576a36/src/lerobot/robots/so_follower/so_follower.py)
accepts keys such as `shoulder_pan.pos` and `elbow_flex.pos`. The five arm values are degrees in that mode.
`gripper.pos` remains a separate 0–100 opening value; it isn't an angle in this five-joint plan.

Prepare and inspect the arm targets without connecting anything:

```python
degrees = np.rad2deg(pos)
actions = [{f"{name}.pos": float(angle) for name, angle in zip(names, row)} for row in degrees]
print(actions[0])  # five arm targets; no gripper command
```

Before a hardware run, match each joint's sign and zero to the URDF's **new calibration**, using measured poses;
a unit conversion cannot repair a wrong zero. LeRobot's
[calibration migration guide](https://huggingface.co/docs/lerobot/main/en/backwardcomp#hardware-api-redesign)
shows why old offsets and signs cannot be reused blindly. Plan from the **observed** start configuration. Verify
that the jaw is physically closed, the base and obstacles match the model, and any opening at the goal has room.

In your separately configured LeRobot program, after calibration and start-pose agreement, the handoff is:

```python
# Interface sketch only: follower is your connected, calibrated SO-101 with use_degrees=True.
import time

start = time.monotonic()
for due, action in zip(ts, actions):
    remaining = start + due - time.monotonic()
    if remaining < -1 / hz:
        raise RuntimeError("Missed a target deadline: stop and replan from observation")
    time.sleep(max(0., remaining))
    sent = follower.send_action(action)
    if any(abs(sent[key] - value) > 1e-6 for key, value in action.items()):
        raise RuntimeError("Driver clipped a target: the planned timing no longer applies")
```

`max_relative_target` can cap the change from measured position and the driver returns what it actually sent.
Choose it in the driver's units. Clipping changes the commanded path and timing; don't silently continue the
schedule. A missed deadline mustn't trigger a burst of overdue commands. This sketch only detects those cases;
your hardware program must handle the exception by holding or stopping safely and checking observations. Python
sleep and USB writes don't provide a real-time guarantee. Track measured error too: an accepted target isn't an
arrived joint.

Choose hardware limits well below the servo's supported speed and acceleration, then verify tracking under the
actual load. The notebook's limits and slowdown are examples, not SO-101 ratings. Gravity, torque saturation,
backlash, payloads and cable clearance aren't modelled. Read the manufacturer's and driver's setup instructions;
physical execution is at your own risk. This is where chapter 12's production checks begin.

## Break it

1. **A bad seed at a limit corner.** Set `goal = r.fk(r.joint_limits()[1] - 0.001)`. Try
   `NumericalIK(r.kinematics, restarts=0).solve_from(goal, r.joint_limits()[1] - 0.2)`, then start 0.01 rad away.
   Import `NumericalIK` from `core.kinematics.numerical_ik`. Why can the first fail even though you constructed a
   reachable goal?
2. **Open the jaw.** In the notebook's mesh experiment (repository checkout required), change `jaw_angle` from 0
   to 1 rad. `tools.fit_capsules.uncovered` measures points protruding beyond the committed gripper capsules.
   Which assumption of your collision check did you break?
3. **Remove damping.** At `q = [0, 0, -1.34, 0, 0]`, compare the smallest singular value of
   `r.kinematics.jacobian(q)[:3, 1:3]` with its value at zero. Compare a DLS step with damping 0.001 and 0 for an
   error along the weak direction. The projected five-joint task has dependent rows, so setting damping to zero
   can also make its linear solve fail outright. Which part of chapter 02's ellipse explains both observations?

## Check your understanding

- Why can't a five-joint arm satisfy every six-dimensional pose request?
- Why does an IK solution still need a planner? Why check again after timing?
- Does converting radians to degrees establish the hardware's joint zeros?
- Why can't the gripper-opening command be appended to the checked five-joint trajectory?

**Exercise A5:** implement `dls_step(J, e, damping)` and a clamped `solve(kinematics, goal, q0)` loop. The checker tries
rank-deficient Jacobians and ten nearby SO-101 targets, checks the position and approach axis independently, and
observes every FK evaluation for joint-limit violations. Reference: `python -m exercises check A5 --solutions`.

SO-101 names the robot model. The course is not affiliated with or endorsed by TheRobotStudio.
