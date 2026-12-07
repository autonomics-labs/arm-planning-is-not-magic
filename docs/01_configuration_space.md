# Configuration Space (C-Space)

> If you don’t understand configuration space, motion planning will always feel like magic.

This document explains **configuration space (C-space)** from first principles and shows why *all serious robot arm planning happens there*, not in Cartesian space.

## At a glance

- **Explain** why one point in C-space describes the *whole* arm, and why planners search there instead of in x, y, z.
- **Predict** what shape a simple round obstacle carves out of C-space, and why checking only the hand gets it wrong.
- **Estimate** why grids stop working past a few joints, which is the reason sampling-based planners exist.
- **Time:** ~20 min reading + ~20 min notebook. **Prerequisites:** [Setup](00_setup.md), comfort with sine and cosine.

---

## 1. What Is Configuration Space?

A robot’s **configuration** is the *minimum set of variables* needed to completely describe its pose.

For a robot arm, those variables are its **joint values**.

### Example: 2-DOF Planar Arm

$$
q = [\theta_1, \theta_2]
$$

This vector lives in:

$$
\mathcal{C} = \mathbb{R}^2
$$

This space is called **configuration space**, or **C‑space**.

> A single point in C‑space represents the *entire robot*, not just its end‑effector.

---

## 2. C‑Space vs Task Space (Why This Matters)

### Task (Cartesian) Space

* Describes **end-effector position and orientation**
* Example: $(x, y) \in \mathbb{R}^2$

### Configuration Space

* Describes **joint angles**
* Example: $(\theta_1, \theta_2) \in \mathbb{R}^2$

### Critical Difference

* Many **C‑space points map to the same task‑space point**
* Task‑space paths ignore joint limits, singularities, and collisions

> The robot does **not** move in task space.
> It only moves in configuration space.

This is why planning in Cartesian space alone fails for real robots.

---

## 3. Forward Kinematics Is a Mapping

Forward kinematics (FK) is a function:

$$
f : \mathcal{C} \rightarrow \mathcal{W}
$$

Where:
* $\mathcal{C}$ = configuration space
* $\mathcal{W}$ = workspace (task space)

For a planar 2-DOF arm:

$$
x = l_1\cos\theta_1 + l_2\cos(\theta_1 + \theta_2)
$$

$$
y = l_1\sin\theta_1 + l_2\sin(\theta_1 + \theta_2)
$$

Important consequences:

* FK is **many‑to‑one**
* C‑space is usually **higher dimensional** than workspace

---

## 4. Joint Limits Define the Shape of C‑Space

Real joints are limited:

$$
\theta_i^{min} \le \theta_i \le \theta_i^{max}
$$

For a 2‑DOF arm:

* C‑space becomes a **bounded square**
* Often visualized as a torus if joints wrap

> C‑space is not infinite — it has structure.

These limits are **hard constraints**.

No planner is allowed to violate them.

---

## 5. Obstacles Live in C‑Space (Not Where You Expect)

An obstacle in workspace becomes a **region of forbidden configurations** in C‑space.

### Key idea

> An obstacle in Cartesian space turns into a *curved, unintuitive shape* in C‑space.

This is why:

* Collision checking is done in C‑space
* Obstacle shapes look "weird" in joint space

Even a simple circular obstacle can carve out complex forbidden regions.

![Left: a 2-link arm and two round obstacles in the workspace, with a free pose in blue and a colliding pose in red. Right: the same scene in C-space, where the obstacles become two tall curved bands plus a corner patch, and each arm pose is a single point.](figures/01_cspace_2link_twin.png)

*What to notice:* the red pose collides because its **first link** crosses the right-hand disk, while its hand is outside it.
In C-space that pose is one red cross inside a curved band, so the planner only has to ask "is this point inside a band?".

---

## 6. Free Space vs Forbidden Space

C-space is split into two sets:

* $\mathcal{C}_{free}$ — collision-free configurations
* $\mathcal{C}_{obs}$ — configurations in collision

Planning is simply:

> Find a continuous path through $\mathcal{C}_{free}$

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

C‑space does **not**:

* Encode time
* Encode velocity
* Encode acceleration
* Encode smoothness

Those come **later**.

> C‑space only answers: *Which configurations are allowed?*

---

## 10. How This Maps to Real Planners

| Concept         | Real System            |
| --------------- | ---------------------- |
| C‑space         | Joint state space      |
| FK              | Robot model            |
| Joint limits    | URDF / hardware limits |
| C‑free          | Collision checker      |
| Path in C‑space | Planner output (`planners/`) |

If you understand this mapping, MoveIt stops being mysterious.

---

## 11. Takeaway (Read This Twice)

> Motion planning is **not** about moving an end‑effector.
> It is about moving a **point through a high‑dimensional space**.

Once that clicks, everything else becomes engineering.

---

## 12. What Comes Next

Now that we understand C‑space, the next questions are natural:

1. How exactly do joint angles become a pose, and how fast does the hand move when a joint turns? (Forward kinematics and the Jacobian)
2. How do we *invert* FK? (Inverse Kinematics)
3. How do we mark forbidden regions? (Collision checking)
4. How do we move through free space? (Path planning)

Read more here:

[Configuration Space - Tufts University](https://www.cs.tufts.edu/comp/150IR/hw/cspace.html)

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb)

The notebook sweeps a 2-link arm (link lengths 1.0 m and 0.8 m) over a 50 × 50 grid of joint angles and paints
every configuration where either link touches a disk at (1.2, 0.5) with radius 0.3:

```bash
jupyter notebook notebooks/01_configuration_space.ipynb
```

> [!TIP]
> **Break it.** Each experiment changes one line in the notebook's collision cell (`obstacle_center = …`,
> `obstacle_radius = …`), then re-runs that cell and the plot below it. Predict first, then run.
>
> 1. **Check only the hand.** The notebook already counts both: the tip-only test finds **43** forbidden
>    configurations out of 2,500, the either-link test finds **144**. **Predict** what a planner using the
>    tip-only test would do near the disk. **You should see** that about two thirds of the real collisions are
>    invisible to it: those are arms whose elbow or forearm passes through the disk while the hand stays outside.
> 2. **Move the obstacle onto the base:** `obstacle_center = np.array([0.0, 0.0])`. **Predict** how much of
>    C-space is left. **You should see** all **2,500 of 2,500** configurations forbidden: the first link always
>    starts inside the disk, so a "small" obstacle leaves the planner nowhere to go.
> 3. **Double the radius:** `obstacle_radius = 0.6`. **Predict:** twice as many forbidden configurations?
>    **You should see** **514**, about 3.6 times more, because the disk's area grows 4× and C-obstacles do not
>    scale like the shapes that make them.

## Check yourself

```bash
python -m exercises check 01
```

Write `arm_hits_circle` in `exercises/ch01_configuration_space.py`: the either-link test from experiment 1, in a
few lines. The check tells you which poses you got wrong.

## Exercises

1. **C-space dimensions.** A 2-DOF arm has C-space ℝ². What is the C-space of a 6-DOF UR5? List each joint's physical meaning (base rotation, shoulder, elbow, etc.) and look up its actual limit range with `UR5RobotModel().joint_limits()` (the values come from `robots/ur5/ur5.urdf`). What is the total volume of the bounded C-space in radians⁶?

2. **Sampling bias.** In `core/state_space.py`, modify `sample_uniform()` so joint 1 (the base rotation) only samples positive angles — clamp `lower[0]` to `max(lower[0], 0)` inside `sample_uniform()`. Plan to a left-side goal (e.g. `q_goal = np.array([-1.5, -1.57, 1.57, -1.57, -1.57, 0.0])`) using the from-scratch planners (`planners/scratch.py`, e.g. via `python demos/05_compare_planners.py --backend scratch` or `ScratchPlanner`) before and after your edit. (Notice OMPL samples internally in C++, whereas `planners/scratch.py` calls `JointStateSpace.sample_uniform()` on every iteration.) How does restricting the base joint affect the planner's ability to reach goals on the left side of the workspace, and why does this happen geometrically in C-space?

3. **C-obs is not a simple shape.** If a solid sphere sits at the center of the UR5's workspace, describe (or sketch) what the forbidden region looks like in C-space for joint 1 and joint 2. Is it a circle? Is it a convex region? Why does a simple Cartesian obstacle become a complex shape in joint space? (Hint: think about which `(θ₁, θ₂)` pairs cause a link to pass through the sphere.)

4. **Dimensionality sanity check.** The table in section 8 shows that a 6-DOF arm with N=100 discretization per joint yields 10¹² states. Estimate how much memory (in GB) it would take to store a single bit per state. Compare that to storing a 1000-node RRT tree. What does this tell you about why grid-based planners are infeasible for robot arms?

---

**Previous:** [00 Setup](00_setup.md) · **Next:** [02 Forward Kinematics and the Jacobian](02_forward_kinematics.md)
