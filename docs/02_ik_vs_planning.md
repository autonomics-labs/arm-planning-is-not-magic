# Inverse Kinematics (IK) vs Motion Planning

> One of the most common confusions in robotics is believing that inverse kinematics *is* motion planning.
>
> It is not.

This document explains **what inverse kinematics actually does**, what it **cannot do**, and how it fits into the broader motion‑planning pipeline.

---

## 1. The Core Question IK Answers

Inverse kinematics answers a **single, static question**:

> **Which joint configurations place the end‑effector at a desired pose?**

Mathematically:

```math
[
f(q) = x_{ee}
]
```
IK solves:

```math
[
q ;\text{such that}; f(q) = x_{ee}
]
```
That’s it.

No motion. No time. No obstacles.

---

## 2. IK Is a Mapping, Not a Path

Forward kinematics maps:

```math
[
q \rightarrow x
]
```
Inverse kinematics maps:

```math
[
x \rightarrow {q_1, q_2, ..., q_n}
]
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
[
q = [\theta_1, \theta_2]
]
```
A single (x, y) can often be reached by **two** joint configurations.

Industrial 6‑DOF arms often have:

* 4–8 discrete IK solutions

> IK does not choose *which* solution is better.

---

## 4. What IK Completely Ignores

Inverse kinematics does **not** consider:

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
[
\exists; q(t),; t \in [0,1]
]
```
Such that:

```math
* (q(0) = q_{start})
```
```math
* (q(1) = q_{goal})
```
```math
* (q(t) \in \mathcal{C}_{free}) for all (t)
```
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
q_start ───────► q₂   (only one is reachable)
```

Planning *selects* among IK solutions.

---

## 8. Analytical IK vs Numerical IK

### Analytical IK (e.g., OPW Kinematics)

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

## 9. OPW's Model and the Current UR5 Mismatch

OPW is a closed-form solver for a particular family of industrial-arm geometries. It enumerates up to eight analytical branches **for that model**. Closed-form arithmetic does not make an incompatible robot model accurate.

**In this repository, OPW is an approximation for the UR5, with substantial model error.** `UR5RobotModel.fk()` uses the bundled URDF chain, while `OPWParameters.make_ur5()` describes a different geometry. A finite OPW candidate is therefore not automatically a solution for the URDF robot.

For the notebook's known configuration `q = [0.5, -0.5, 0.3, -0.7, 0.2, 0.0]`, the URDF target position is approximately `[0.646879, 0.571558, 0.324815]` m. Evaluating its eight finite OPW candidates with URDF FK gives position errors from **0.572251 to 1.098508 m**. Even the best candidate misses by about 57 cm; these errors are not floating-point noise.

[Notebook 02](../notebooks/02_ik_solutions.ipynb) computes and displays these residuals. [Issue #33](https://github.com/sshaizkhan/arm-planning-is-not-magic/issues/33) tracks replacing OPW with a UR5-compatible IK solver; that replacement is still pending. The current solver can illustrate branch enumeration, but its candidates must pass an independent FK pose-tolerance check before being used as Cartesian goals. `IKSolver.solve()` currently checks finiteness, joint limits, and collisions; it does **not** perform this pose-residual check for the caller.

The intended stack is:

```
Pose goal
   ↓ IK
Joint candidates
   ↓ FK pose check + joint limits + collision check
Validated goal configurations
   ↓ OMPL / planner
Collision‑free path
```

OPW does **not** replace planning.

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
* Generate goal configurations (IK)

The next missing piece is obvious:

> **Which configurations are forbidden?**

That is the job of **collision checking**.

## Exercises

1. **Counting IK candidates.** Call `OPWKinematics.inverse_kinematics()` for a pose directly above the robot (high Z, zero XY offset, wrist pointing straight down). How many finite candidates are returned? Now tilt the wrist 45 degrees. Compare every candidate with `robot.fk()` before calling it a UR5 solution. Why can OPW's own FK agree while the URDF FK disagrees?

2. **When IK fails on reachable poses.** IK can return no solutions even when a pose is geometrically reachable. Give two distinct reasons this can happen. (Hint: one involves the solution falling outside joint limits, the other involves the numerical structure of the solver.) For each reason, describe a concrete UR5 configuration that would trigger it.

3. **IK interpolation is not planning.** Take two reachable poses that are close in Cartesian space. First verify that your chosen IK candidates reach the requested poses under the same robot FK model; the current OPW/UR5 pair may fail this step (see #33 above). With a matching solver, select the closest solutions by joint distance and linearly interpolate between them in joint space. Write a test that checks every interpolated configuration with the robot's `in_collision()` method. Why can this naive path still collide?

4. **IK solution selection matters.** A single Cartesian goal can have up to 8 IK solutions for a 6-DOF arm. Write a function that takes a current joint configuration `q_current` and a list of IK solutions, and returns the solution that minimizes joint-space distance to `q_current`. Run it on a demo scene. Does the closest-by-joints solution always correspond to the most intuitive motion?

---

Continue with:

[Collision Checking](03_collision_checking.md)
