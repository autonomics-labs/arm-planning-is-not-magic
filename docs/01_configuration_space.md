# Configuration Space (C-Space)

> If you don’t understand configuration space, motion planning will always feel like magic.

## At a glance

- **Explain** why one point in C-space describes the *whole* arm, and why planners search there instead of in x, y, z.
- **Predict** what shape a simple round obstacle carves out of C-space, and why checking only the hand gets it wrong.
- **Estimate** why grids stop working past a few joints, which is the reason sampling-based planners exist.
- **Time:** ~20 min reading + ~20 min notebook. **Prerequisites:** [Setup](00_setup.md), comfort with sine and cosine.

[Watch the 28-second clip](https://autonomics-labs.github.io/arm-planning-videos/#01-configuration-space): *Configuration space: where obstacles really live*, narrated, with captions.

---

## 1. What Is Configuration Space?

A robot’s **configuration** says where every point of the robot is; for an arm, the **joint values** are enough.

### Example: 2-DOF Planar Arm

"DOF" means *degrees of freedom*: how many independent numbers it takes to pose the robot. For an arm that is a single chain of one-axis joints, like this one or the UR5, that is its number of joints.

```math
q = [\theta_1, \theta_2]
```

Each angle can take any value in its joint range, so $`q`$ lives in a **bounded square** of $`\mathbb{R}^2`$:

```math
\mathcal{C} = [\theta_1^{min}, \theta_1^{max}] \times [\theta_2^{min}, \theta_2^{max}]
```

(If both joints can spin all the way round, the square's opposite edges are glued together and C-space is a torus: see section 4.)

This space is called **configuration space**, or **C‑space**.

> A single point in C‑space represents the *entire robot*, not just its end‑effector.

---

## 2. C‑Space vs Task Space (Why This Matters)

### Task (Cartesian) Space

* Describes **end-effector position and orientation**
* Example: $`(x, y) \in \mathbb{R}^2`$

### Configuration Space

* Describes **joint angles**
* Example: $`(\theta_1, \theta_2) \in [-\pi, \pi]^2`$, a bounded square (a torus if the joints spin freely)

### Critical Difference

* Many **C‑space points map to the same task‑space point**
* Task‑space paths ignore joint limits, collisions, and singularities (poses where the arm loses a direction of motion, see [chapter 02](02_forward_kinematics.md))

> The motors only move joints.
> Every motion, even a straight line of the tool, is really a path through configuration space.

Cartesian planners (a straight weld, a straight approach) do exist, but they have to turn every pose into joint angles with IK, and that is exactly where they fail: a joint limit, a singularity, or the elbow hitting something.

---

## 3. Forward Kinematics Is a Mapping

Forward kinematics (FK) is a function:

```math
f : \mathcal{C} \rightarrow \mathcal{W}
```

Where:
* $`\mathcal{C}`$ = configuration space
* $`\mathcal{W}`$ = task space: the tool's position (and, for a full 6-DOF arm, its orientation)

("Workspace" means different things in different books. This course uses it for the room the robot moves in;
Lynch & Park, §2.7, use it for the set of tool poses the arm can reach, and "task space" for the space a task is
written in.)

For a planar 2-DOF arm:

```math
x = l_1\cos\theta_1 + l_2\cos(\theta_1 + \theta_2)
```

```math
y = l_1\sin\theta_1 + l_2\sin(\theta_1 + \theta_2)
```

Important consequence:

* FK is **many‑to‑one**: several configurations can put the tool in the same place (two for this arm, up to eight
  for the UR5)

---

## 4. Joint Limits Define the Shape of C‑Space

Real joints are limited:

```math
\theta_i^{min} \le \theta_i \le \theta_i^{max}
```

For a 2‑DOF arm:

* C‑space becomes a **bounded square**
* If a joint can spin all the way round, θ = −π and θ = +π are the same angle, so opposite edges of the square are glued together. Glue both pairs of edges and the square becomes a torus (a doughnut)

> C‑space is not infinite — it has structure.

These limits are **hard constraints**.

No planner is allowed to violate them.

---

## 5. Obstacles Live in C‑Space (Not Where You Expect)

An obstacle in workspace becomes a **region of forbidden configurations** in C‑space.

### Key idea

> An obstacle in Cartesian space turns into a *curved, unintuitive shape* in C‑space.

This is why:

* A planner asks one question per configuration, "is this point in $`\mathcal{C}_{obs}`$?", and the collision checker answers it by placing the links in the 3D world (forward kinematics) and testing them against the obstacles there; nobody ever draws $`\mathcal{C}_{obs}`$
* Obstacle shapes look "weird" in joint space

Even a simple circular obstacle can carve out complex forbidden regions.

<cspace-twin data-preset="chapter01"><img src="figures/01_cspace_2link_twin.png" alt="Left: a 2-link arm and two round obstacles in the workspace, with a free pose in blue and a colliding pose in red. Right: the same scene in C-space, where the obstacles become two tall curved bands (the small corner patch is the right-hand band wrapping round from θ1 = +π to −π, and matching arrowheads on opposite edges mark where each band continues), the two bands split the free space into two separate pieces, and each arm pose is a single point."></cspace-twin>

*What to notice:* the red pose (on the website, press **Test hit** to jump to it) collides because its **forearm** (the second link) passes through the right-hand disk, while its hand is outside it.
In C-space that pose is one red cross inside a curved region, so the planner only has to ask "is this point inside?".
The tall vertical bands are the poses where the *first* link hits a disk, whatever the elbow does.
A band that leaves one edge of the square returns on the opposite edge, where a matching arrowhead marks it: −π and +π are the same angle (section 4, and *Torus* in the [glossary](glossary.md)).

---

## 6. Free Space vs Forbidden Space

C-space is split into two sets:

* $`\mathcal{C}_{free}`$ — collision-free configurations
* $`\mathcal{C}_{obs}`$ — configurations in collision

Planning is simply:

> Find a continuous path through $`\mathcal{C}_{free}`$

Nothing more. Nothing less.

---

## 7. Why Shortest Paths Are Not Obvious

In task space:

* A straight line *looks* optimal

In C‑space:

* That same motion may:

  * Violate joint limits
  * Cause self‑collision
  * Require large joint motion

> Shortest Cartesian path ≠ shortest joint‑space path

This is one of the biggest conceptual hurdles in robotics.

---

## 8. Dimensionality Explosion (Why Planning Is Hard)

| Robot              | DOF | C‑Space Dimension |
| ------------------ | --- | ----------------- |
| Planar arm         | 2   | 2                 |
| Industrial arm     | 6   | 6                 |
| Mobile manipulator | 10+ | 10+               |

A grid with N = 100 cells per joint has 100² = 10⁴ cells for the planar arm, but 100⁶ = 10¹² for a 6-DOF arm.

Each extra DOF:

* Multiplies complexity
* Breaks grid‑based methods

This is why **sampling‑based planners** exist.

---

## 9. What Configuration Space Is *Not*

C‑space only answers *which configurations are allowed*. It has no time axis, so velocity, acceleration and
smoothness come later, in chapters [06](06_path_smoothing.md) and [07](07_path_vs_trajectory.md).

---

## 10. How This Maps to Real Planners

| Concept         | Real System            |
| --------------- | ---------------------- |
| C‑space         | Joint state space      |
| FK              | Robot model            |
| Joint limits    | URDF (the robot description file: links, joints, limits) / hardware limits |
| C‑free          | Collision checker      |
| Path in C‑space | Planner output (`planners/`) |

If you understand this mapping, MoveIt stops being mysterious.

---

## 11. Takeaway (Read This Twice)

> Motion planning is **not** about moving an end‑effector.
> It is about moving a **point through a high‑dimensional space**.

Once that clicks, everything else becomes engineering.

**Further reading:**

- S. M. LaValle, [*Planning Algorithms*](http://lavalle.pl/planning/), ch. 4, "The Configuration Space" (free online)
- K. M. Lynch & F. C. Park, [*Modern Robotics*](https://hades.mech.northwestern.edu/index.php/Modern_Robotics), ch. 2,
  "Configuration Space" (free book and videos)
- [Configuration Space - Tufts University](https://www.cs.tufts.edu/comp/150IR/hw/cspace.html) (course notes)

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/01_configuration_space.ipynb) *(the first visit downloads about 55 MB)*

The notebook sweeps a 2-link arm (link lengths 1.0 m and 0.8 m) over a 50 × 50 grid of joint angles and paints
every configuration where either link touches a disk at (1.2, 0.5) with radius 0.3:

```bash
pip install -e ".[notebooks]"   # once: Jupyter and the notebook extras
jupyter notebook notebooks/01_configuration_space.ipynb
```

> [!TIP]
> **Break it.** Each experiment changes one line in the notebook's collision cell (`obstacle_center = …`,
> `obstacle_radius = …`), then re-runs that cell and the plot below it. Predict first, then run.
>
> 1. **Check only the hand.** The notebook already counts both: the tip-only test finds **43** forbidden
>    configurations out of 2,500, the either-link test finds **144**. **Predict** what a planner using the
>    tip-only test would do near the disk. **You should see** that 101 of the 144 real collisions (70 %) are
>    invisible to it: those are arms whose elbow or forearm passes through the disk while the hand stays outside.
> 2. **Move the obstacle onto the base:** `obstacle_center = np.array([0.0, 0.0])`. **Predict** how much of
>    C-space is left. **You should see** all **2,500 of 2,500** configurations forbidden: the first link always
>    starts inside the disk, so a "small" obstacle leaves the planner nowhere to go.
> 3. **Double the radius:** `obstacle_radius = 0.6`. **Predict:** twice as many forbidden configurations?
>    **You should see** **514**, about 3.6 times more. It is not 2× (the radius) or 4× (the area): the
>    C-obstacle grows by however many link poses newly touch the disk.

## Check yourself

```bash
python -m exercises check 01
```

Write `arm_hits_circle` in `exercises/ch01_configuration_space.py`: the either-link test from experiment 1, in a
few lines. The check tells you which poses you got wrong.

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>If the end effector is outside every obstacle, is the arm collision-free?</strong></summary>

**No.** Any link can hit an obstacle while the hand is clear. In this chapter's "Break it", checking only the tip finds 43 forbidden configurations out of 2,500; checking both links finds 144.

</details>

<details>
<summary><strong>Is a straight line in the workspace also a straight line in C-space?</strong></summary>

**Usually not.** The map from joint angles to positions is nonlinear, so a straight tool motion is a curve in C-space, and a straight joint-space edge sweeps a curved tool path.

</details>

<details>
<summary><strong>Does a small obstacle always make a small C-obstacle?</strong></summary>

**No.** Put a small obstacle next to the shoulder and it blocks a whole band of θ₁, whatever θ₂ is. A C-obstacle's size depends on *where* the obstacle sits relative to the links, not just on its size.

</details>

<details>
<summary><strong>Why is the C-space of two freely turning joints a torus, not a square?</strong></summary>

**Because θ = −π and θ = +π are the same angle.** Gluing the square's opposite edges together twice gives a doughnut, so a path can leave one edge and come back on the other.

</details>

## Exercises

1. **C-space dimensions.** A planar 2-DOF arm's C-space is a bounded square of joint angles (a torus if the joints spin all the way round, section 4). What is the UR5's? List each joint's physical meaning (base rotation, shoulder, elbow, etc.) and look up its actual limit range with `UR5RobotModel().joint_limits()` (the values come from `robots/ur5/ur5.urdf`). What is the total volume of this box in radians⁶? Five joints allow ±2π: how many points of the box describe the very same arm pose?

2. **Sampling bias.** In `core/state_space.py`, clamp `lower[0]` to `max(lower[0], 0)` inside `sample_uniform()`, so the base joint is only ever *sampled* at positive angles. Use demo 05's scene (a 10 cm sphere at `(0.25, 0.25, 0.5)`) and start `q_start = np.array([0, -np.pi/2, np.pi/2, -np.pi/2, -np.pi/2, 0])`, and plan to the left-side goal `q_goal = np.array([-1.5, -1.57, 1.57, -1.57, -1.57, 0.0])` with `ScratchPlanner` (`'RRT'`, `'RRT*'`, `'RRT-Connect'`, `'PRM'`; `timeout=3.0`, seeds 0–9), before and after the edit. (Notice OMPL samples internally in C++, whereas `planners/scratch.py` calls `JointStateSpace.sample_uniform()` on every iteration.) **Predict** first. You should find they all still succeed: the straight move is free, and every planner can aim at the goal itself (goal bias, a goal tree, or a roadmap node). Now add a 12 cm sphere on that straight move, at the tool position halfway along it (`Sphere(robot.fk((q_start + q_goal) / 2)[:3, 3], 0.12)`), and repeat. Which planners fail now, which still succeed, and why? (Hint: which ones need *random* samples on the left to find a way around?)

3. **C-obs is not a simple shape.** If a solid sphere sits 0.5 m in front of the UR5 at shoulder height, describe (or sketch) what the forbidden region looks like in C-space for joint 1 and joint 2. Is it a circle? Is it a convex region? Why does a simple Cartesian obstacle become a complex shape in joint space? (Hint: think about which `(θ₁, θ₂)` pairs cause a link to pass through the sphere.)

4. **Dimensionality sanity check.** The table in section 8 shows that a 6-DOF arm with N=100 discretization per joint yields 10¹² states. Estimate how much memory (in GB) it would take to store a single bit per state. Compare that to storing a 1000-node RRT tree. What does this tell you about why grid-based planners are infeasible for robot arms?

---

**Previous:** [00 Setup](00_setup.md) · **Next:** [02 Forward Kinematics and the Jacobian](02_forward_kinematics.md)
