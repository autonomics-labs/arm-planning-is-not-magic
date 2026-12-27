# Inverse Kinematics (IK) vs Motion Planning

> One of the most common confusions in robotics is believing that inverse kinematics *is* motion planning.
>
> It is not.

## At a glance

- You will distinguish static **inverse kinematics** ($`T \mapsto \{q_1, \dots, q_8\}`$) from continuous, collision-free **motion planning** ($`q(s) \in \mathcal{C}_{\text{free}}`$).
- You will inspect how `URKinematics` analytically enumerates up to eight UR5 branches on the shared URDF chain, and how `IKSolver` filters limits and collisions.
- You will predict why naive joint-space interpolation between valid IK solutions still clips obstacles.
- **Time:** ~20 min reading + ~15 min notebook. **Prerequisites:** [02 Forward Kinematics and the Jacobian](02_forward_kinematics.md).

This document explains **what inverse kinematics actually does**, what it **cannot do**, and how it fits into the broader motion‑planning pipeline.

[Watch the 37-second clip](https://autonomics-labs.github.io/arm-planning-videos/#03-ik-vs-planning): *IK is not planning*, narrated, with captions.

---

## 1. The Core Question IK Answers

Inverse kinematics answers a **single, static question**:

> **Which joint configurations place the end‑effector at a desired pose?**

Mathematically:

```math
f(q) = x_{ee}
```

IK solves:

```math
q \;\text{such that}\; f(q) = x_{ee}
```

That’s it.

No motion. No time. No obstacles.

---

## 2. IK Is a Mapping, Not a Path

Forward kinematics maps:

```math
q \rightarrow x
```

Inverse kinematics maps:

```math
x \rightarrow \{q_1, q_2, \dots, q_n\}
```

### Visual intuition

```
Task space (pose goal)

      ●  target pose

            ↓ IK

C-space (joint solutions)

   θ2 ↑
      |   ● q₁
      |   ● q₂
      |   ● q₃
      |
      |________→ θ1
```

Key observation:

> IK returns **points**, not **paths**.

---

## 3. Multiple IK Solutions Are the Norm

For most robot arms:

* There are **multiple valid IK solutions**
* Example: elbow‑up vs elbow‑down

### 2‑DOF planar arm example

```math
q = [\theta_1, \theta_2]
```

A single (x, y) can often be reached by **two** joint configurations.

Typical industrial 6‑DOF arms (spherical-wrist arms and the UR family) have:

* up to 8 discrete IK solutions for a pose (a general 6R arm can have up to 16; Raghavan & Roth 1993)

> Geometric IK (`URKinematics`) does not choose *which* solution is better.

---

## 4. What IK Completely Ignores

Pure geometric IK does **not** consider:

* ❌ Joint‑space distance from current configuration
* ❌ Collisions (self or environment)
* ❌ Singularities (unless explicitly handled)
* ❌ Velocity or acceleration limits
* ❌ Smoothness or feasibility of motion

IK answers *“Can I be here?”*, not *“How should I get there?”*

---

## 5. Why IK Alone Is Dangerous

### Example failure mode

```
q_start ●───────────────┐
                        │   obstacle
                        │   in C-space
                        │
q_goal  ●───────────────┘
```

IK gives you `q_goal`, but:

* The straight‑line motion in joint space collides
* A different IK solution might work
* Or no safe path may exist at all

IK cannot tell you this.

---

## 6. Motion Planning Solves a Different Problem

Motion planning asks:

> **Is there a continuous, collision‑free path between two configurations?**

Formally:

```math
\exists\; q(s),\; s \in [0, 1]
```

Such that:

* $`q(0) = q_{\text{start}}`$
* $`q(1) = q_{\text{goal}}`$
* $`q(s) \in \mathcal{C}_{\text{free}}`$ for all $`s \in [0, 1]`$

($`s`$ is a path parameter, not time: it only says how far along the path you are. Time comes in [Chapter 7](07_path_vs_trajectory.md).)

This is a **connectivity problem**, not an inversion problem.

---

## 7. How IK and Planning Work Together

In real systems:

1. IK generates **candidate goal configurations**
2. Verify each candidate's pose with the robot's FK, then check joint limits and collisions
3. The planner tries to **connect** start → a validated goal
4. Candidates that fail those checks or cannot be connected are discarded

### Visual intuition

```
Pose goal
   ↓ IK
{ q₁, q₂, q₃ }
      ↓ planning
q_start ───────► q₂   (only q₂ can be connected by a collision-free path)
```

Planning *selects* among IK solutions.

---

## 8. Analytical IK vs Numerical IK

### Analytical IK (the UR-family solver here)

* Closed‑form
* Deterministic
* Extremely fast
* Enumerates solution branches when the robot matches the solver's geometric assumptions

### Numerical IK

* Iterative
* May fail or converge slowly
* Sensitive to initial guess

> Industrial systems strongly prefer analytical IK when available.

---

## 9. UR-Specific IK Uses the Same Geometry as FK

`URKinematics` analytically inverts the same joint chain that `URDFKinematics` uses for FK. Its geometric decomposition follows [Hawkins (2013), *Analytic Inverse Kinematics for the Universal Robots UR-5/UR-10 Arms*](https://hdl.handle.net/1853/50782), expressed in the frames of our bundled URDF:

1. Remove the fixed tool transform and resolve the two shoulder sides from the lateral offset.
2. Resolve wrist orientation. The three parallel arm axes contribute one combined pitch, leaving two wrist-bend branches.
3. Solve the planar two-link triangle for each elbow side, then recover the remaining wrist angle.
4. Check every candidate with the same FK chain and merge duplicate singular branches.

Two shoulder sides × two wrist bends × two elbow sides gives **up to eight** branches. Some targets have fewer. At a wrist singularity a free angle is chosen with `wrist_angle=0.0` by default; this returns representatives of the solution family. An unreachable target returns an empty `(0, 6)` array, not eight rows of NaNs. Malformed or nonrigid target matrices raise `ValueError`.

![Eight exact UR5 IK branches in 3D and their joint-angle heatmap](figures/03_ik_branches.png)

*What to notice: all eight 3D arm shapes on the left place the end-effector at the exact same yellow-star pose (max FK residual $`4.5 \times 10^{-16}\text{ m}`$), yet the heatmap on the right shows the joint angles, signs included, changing from branch to branch in every joint: the shoulder side flips $`q_1`$, the elbow side flips $`q_3`$, and the wrist bend flips $`q_5`$.*

<ur5-viewer data-preset="chapter03"><em>The interactive 3D view needs JavaScript; the figure above shows the same eight branches.</em></ur5-viewer>

*Try it:* predict how many arms can put the tool on the axes, then press **Show IK ghosts**. Each translucent arm is one branch that `URKinematics` returned (exported from Python, not recomputed in the browser). Click a branch and the tool-to-target readout drops to 0.0 mm.
**What you're looking at:** Universal Robots' own UR5 meshes ([robots/ur5/meshes/NOTICE](../robots/ur5/meshes/NOTICE)), for display only.
Planning never sees them: collision checking uses the simple capsule model of [Chapter 4](04_collision_checking.md).
Those capsules are sized to enclose these meshes, so a planned path keeps the drawn arm clear of every obstacle.

The guarantee is numerical agreement with **this URDF model**, not calibration accuracy for a physical arm. Regression tests sample 1,000 in-limit configurations and require every returned branch's FK to agree with the target position and rotation matrix within `1e-9`.

The URDF is loaded once per file path. Its literal joint origins, axes, fixed tool transform and limits supply both solvers; there is no second DH (Denavit–Hartenberg) parameter table, the classic four-numbers-per-joint way of describing an arm. `robot.joint_limits()` returns copies of the URDF bounds: five joints span ±6.283185 rad and the elbow spans ±3.141593 rad. The raw IK solver returns one angle representative per geometric branch in `[-π, π)`. With ±2π limits, each branch also has 2π-shifted copies inside the limits (up to 32 per branch here); `IKSolver` compares only the `[-π, π)` copies, so its "nearest" means nearest among those. Collision capsules use the same chain, with conservative radii derived from the URDF collision bodies.

```python
import numpy as np
from core.pose_utils import IKSolver
from core.robot_model import UR5RobotModel

robot = UR5RobotModel()
target = robot.fk(np.array([0.5, -1.0, 1.5, -0.7, 0.8, 0.2]))
goal = IKSolver(robot).solve(target, reference_q=np.zeros(6))
if goal is not None:
    assert np.allclose(robot.fk(goal), target, atol=1e-9, rtol=0)
```

`IKSolver(robot)` uses this solver by default, filters joint limits, checks collisions in distance order, and returns `None` if no candidate survives. The raw solver separates geometric branch enumeration from those application checks. [Notebook 03](../notebooks/03_ik_solutions.ipynb) displays the branches and their measured FK residuals.

The previous OPW (ortho-parallel basis with a spherical wrist: a closed-form IK family for 6-axis arms; Brandstötter, Angerer & Hofbaur 2014) approximation missed one URDF target by 0.57–1.10 m. It and its separate vendor parameter tables were removed by [#33](https://github.com/autonomics-labs/arm-planning-is-not-magic/issues/33). A closed-form formula still needs a matching robot model.

```
Pose goal
   ↓ UR-specific IK + shared FK verification
Joint candidates
   ↓ joint limits + collision check
Validated goal configurations
   ↓ planner
Collision-free path
```

Exact IK still does **not** replace planning.

---

## 10. Common Beginner Mistakes

* Using IK in a loop and calling it "planning"
* Interpolating linearly between IK solutions
* Ignoring alternative IK branches
* Blaming planners for IK failures

If you’ve done this — you’re not alone.

---

## 11. Takeaway (Read This Carefully)

> Inverse kinematics answers *where* you can be.
> Motion planning answers *how* you can move.

They solve **orthogonal problems**.

Both are necessary.

---

## 12. What Comes Next

Now that we can:

* Describe configurations (C‑space)
* Compute link poses and velocities (FK and the Jacobian)
* Generate goal configurations (IK)

The next missing piece is obvious:

> **Which configurations are forbidden?**

That is the job of **collision checking**.

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/03_ik_solutions.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/03_ik_solutions.ipynb) *(the first visit downloads about 55 MB)*

```bash
pip install -e ".[notebooks]"                     # once: Jupyter and the notebook extras
jupyter notebook notebooks/03_ik_solutions.ipynb   # hands-on branch & residual plots
python demos/03_ik_goal_3d.py                 # browser 3D: IK goal -> plan around obstacles
python demos/03_ik_goal_3d.py --headless      # non-interactive terminal summary
```

> [!TIP]
> **Break it.** Every snippet below runs on the real UR5 model and Demo 03's box + sphere scene.
>
> 1. **Change:** Call `IKSolver(robot).solve(T_goal, reference_q=q_start)` without `collision_check=robot.in_collision` for a goal near the center box (`[0.4, 0.3, 0.4]`). **Predict:** Since `IKSolver` still returns an exact IK branch (`robot.fk(q) == T_goal`), is that configuration safe for a planner? **Then run:** `python -c "import numpy as np; from core.collision_manager import Box, ShapeCollisionManager, Sphere; from core.pose_utils import IKSolver, make_transform; from core.robot_model import UR5RobotModel; r = UR5RobotModel(); r.set_collision_manager(ShapeCollisionManager(r, [Box([0.4,0,0.4],[0.15,0.15,0.4]), Sphere([0,0.5,0.3],0.1)])); q0 = np.array([0,-1.57,1.05,-1.05,-1.57,0]); T = make_transform([0.4,0.3,0.4], np.eye(3)); q_no = IKSolver(r).solve(T, reference_q=q0); q_ok = IKSolver(r).solve(T, reference_q=q0, collision_check=r.in_collision); print('without check collides:', r.in_collision(q_no), 'with check collides:', r.in_collision(q_ok), 'joint jump [rad]:', round(float(np.linalg.norm(q_no-q_ok)), 3))"` **You should see:** `without check collides: True with check collides: False joint jump [rad]: 5.993` — the nearest IK branch hits the obstacle; passing `collision_check` skips it and picks another exact branch `5.993 rad` away.
> 2. **Change:** Move a target beyond the UR5's reach (`x = 1.05 m`). **Predict:** Does `URKinematics` return an approximate nearest pose or NaN rows? **Then run:** `python -c "import numpy as np; from core.kinematics.ur_kinematics import URKinematics; from core.pose_utils import IKSolver, make_transform; from core.robot_model import UR5RobotModel; r = UR5RobotModel(); T = make_transform([1.05,0,0.3], np.eye(3)); print('raw:', URKinematics(r.kinematics).inverse_kinematics(T).shape, 'solve:', IKSolver(r).solve(T))"` **You should see:** `raw: (0, 6) solve: None` — unreachable targets fail cleanly with an empty array and `None`.
> 3. **Change:** Interpolate linearly in joint space between two collision-free IK endpoints straddling Demo 03's center box (`y = -0.25` to `y = +0.25`). **Predict:** Both endpoints are exact and clear—will the straight joint-space segment stay collision-free? **Then run:** `python -c "import numpy as np; from core.collision_manager import Box, ShapeCollisionManager; from core.pose_utils import IKSolver, make_transform; from core.robot_model import UR5RobotModel; r = UR5RobotModel(); r.set_collision_manager(ShapeCollisionManager(r, [Box([0.4,0,0.4],[0.15,0.15,0.4])])); q0 = np.array([0,-1.57,1.05,-1.05,-1.57,0]); qa = IKSolver(r).solve(make_transform([0.35,-0.25,0.35], np.eye(3)), q0, r.in_collision); qb = IKSolver(r).solve(make_transform([0.35,0.25,0.35], np.eye(3)), qa, r.in_collision); hits = sum(r.in_collision((1-t)*qa + t*qb) for t in np.linspace(0,1,21)); print(f'endpoints collide: {r.in_collision(qa)}, {r.in_collision(qb)}; straight-line hits: {hits}/21')"` **You should see:** `endpoints collide: False, False; straight-line hits: 15/21` — more than two thirds of the naive interpolation clips through the box.

## Check yourself

Edit `select_ik_solution()` in [`exercises/ch03_ik_vs_planning.py`](../exercises/ch03_ik_vs_planning.py) and run the checker:

```bash
python -m exercises check 03
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Why do 8 IK solutions not mean 8 paths?</strong></summary>

**IK only gives goal configurations.** Each one still has to be connected to the start by a collision-free path, and some can't be reached without crossing an obstacle or a joint limit. Planning, not IK, decides which goal is usable.

</details>

<details>
<summary><strong>If IK returns a solution, is the pose reachable without a collision?</strong></summary>

**Not necessarily.** Plain IK ignores obstacles. The goal configuration itself may collide, and even a free goal may have no free path to it.

</details>

<details>
<summary><strong>Should you always pick the IK branch closest to the current joints?</strong></summary>

**It is a good default, not a guarantee.** The closest valid, collision-free branch usually gives the shortest motion (this chapter's exercise), but it can still be blocked from the start.

</details>

## Exercises

1. **Counting IK branches.** Call `URKinematics(robot.kinematics).inverse_kinematics(robot.fk(q))` for several configurations. Which targets have eight branches, and which have fewer? Verify each result with `robot.fk()`. Why do branches merge at a straight elbow or wrist singularity?

2. **Geometric reachability vs application constraints.** Choose a target with several verified branches. Count how many survive a narrower application joint range and a collision check. Can `IKSolver.solve()` return `None` even when raw IK reaches the pose? At a wrist singularity, vary `wrist_angle` and inspect which finite representatives the solver finds.

3. **IK interpolation is not planning.** Attach a `ShapeCollisionManager` with a box between two reachable poses that are close in Cartesian space. Verify the chosen IK branches with `robot.fk()`, select the nearest by joint distance, and interpolate between them in joint space. Check every interpolated configuration with `robot.in_collision()`. Why can the path collide even though both endpoint poses are exact?

4. **IK solution selection matters.** A single Cartesian goal can have up to 8 geometric IK branches on the UR5, and with ±2π joint limits each branch has several 2π-shifted copies inside the limits. Write a function that takes a current joint configuration `q_current` and a list of IK solutions, considers those copies too, and returns the one that minimizes joint-space distance to `q_current`. Run it on a demo scene. Does the closest-by-joints solution always correspond to the most intuitive motion?

---

**Previous:** [02 Forward Kinematics and the Jacobian](02_forward_kinematics.md) · **Next:** [04 Collision Checking](04_collision_checking.md)
