# Collision Checking (The Real Core of Motion Planning)

> Planning is easy.
> **Collision checking is the hard part.**

This document explains what collision checking *actually* is, why it dominates planning time, and how real systems (MoveIt, OMPL, and this repo's capsule checker) reason about collisions in configuration space.

## At a glance

- You will explain why collision checking runs in configuration space and dominates planning runtime (~90%+).
- You will compare discrete point-and-edge sampling vs. continuous checking and capsule-based distance queries.
- You will compute capsule-to-sphere clearance in [`exercises/ch04_collision_checking.py`](../exercises/ch04_collision_checking.py) and predict false negatives caused by missing radii or disabled checks.
- **Time:** ~25 min reading. **Prerequisites:** [03 IK vs Planning](03_ik_vs_planning.md).

---

## 1. What Does “Collision” Mean for a Robot Arm?

A robot arm is not a point.
It is a **collection of rigid bodies** connected by joints.

A configuration $q$ is **valid** if:

* No link intersects the environment
* No link intersects another link (self-collision)
* No joint limit is violated

Formally:

$$
q \in \mathcal{C}_{free}
$$

Otherwise:

$$
q \in \mathcal{C}_{obs}
$$

> Collision checking is a *predicate*:
>
> **Is this configuration allowed? Yes or no.**

---

## 2. Collision Checking Happens in C-Space (Always)

Recall from the previous document:

* A **single point** in C-space represents the *entire robot*
* Obstacles carve out **regions** in C-space

So collision checking answers:

> “Does this point in C-space lie inside a forbidden region?”

### Visual intuition

```
Workspace:                        C-space:

   y ↑                             θ2 ↑
      |                                |
      |   ◯ obstacle                   |   ███████
      |                                | ████  ███
      |                                | ████  ███
      |                                |   ███████
      |________→ x                    |________→ θ1
```

A simple obstacle becomes a complex shape in joint space.

---

## 3. Why Collision Checking Is the Bottleneck

A planner does **not** check collisions once.

It checks collisions:

* Thousands of times
* Sometimes millions
* For every sampled configuration
* For every edge between configurations

Typical breakdown:

| Component              | Time Spent   |
| ---------------------- | ------------ |
| Sampling               | small        |
| Nearest neighbor       | moderate     |
| **Collision checking** | **dominant** |

> Fast collision checking matters more than clever planning logic.

---

## 4. Types of Collision Checking

### 4.1 Self-Collision

* Link–link intersections
* Often precomputed as a **self-collision matrix**
* Adjacent links are usually ignored

Why this matters:

* Self-collision constraints are *configuration dependent*
* They dramatically shrink $\mathcal{C}_{free}$

---

### 4.2 Environment Collision

* Robot vs world
* Requires a geometric model of:

  * Robot links
  * Environment objects

Common representations:

* Meshes (accurate, slow)
* Convex hulls (faster)
* Primitive shapes (fastest)

---

![UR5 arm modeled as link capsules around workspace obstacles with per-capsule clearance values](figures/04_collision_capsules.png)

*What to notice: each UR5 link is inflated from its bone segment by its URDF cylinder radius; negative clearance signals overlap, and the smallest clearance across all capsules measures proximity to collision.*

### 4.3 How this repo does it: capsules and distances

Open [`core/collision_manager.py`](../core/collision_manager.py). One idea runs the whole file:

> The robot is a chain of **capsules** (a line segment with a radius, like a sausage).
> A configuration collides when some capsule's axis gets closer to something than its radius.

So every check is the same question, `distance(segment, thing) <= radius`, asked about four kinds of "thing":

| Thing | How the distance is found |
| ----- | ------------------------- |
| Sphere | Closest point to the center: project the center onto the segment and clamp. Exact. |
| Box (axis-aligned) | Cut the segment where it crosses the box's face planes. On each piece the squared distance is a quadratic, so its minimum is a clamped stationary point. Exact. |
| Cylinder (vertical) | No neat formula. The distance to a **convex** shape is bowl-shaped along a straight line, so a golden-section search finds the minimum (to ~1e-8 m). |
| Another capsule (self-collision) | Closest points of two segments: a two-variable quadratic, clamped (Ericson, *Real-Time Collision Detection* §5.1.9). |
| The floor | The capsule's lowest endpoint minus its radius. |

Two ideas from real libraries (FCL, Bullet) keep this fast:

* **Broadphase, then narrowphase.** First compare cheap axis-aligned bounding boxes and drop every
  (capsule, shape) pair that is obviously far apart. Exact distances are computed only for the survivors.
  Most configurations a planner tries are nowhere near most obstacles, so the broadphase does most of the work.
* **Vectorize.** One NumPy call measures every capsule against every shape of a type at once.

**Self-collision and the allowed-collision matrix.** Some capsule pairs touch in *every* configuration, so
checking them would make every configuration "in collision". They are skipped. That skip list is the
*allowed-collision matrix* (MoveIt calls it the ACM and builds it in the Setup Assistant by sampling random
configurations). Here it follows from two geometric facts:

* Neighbouring capsules share a joint, so they always touch.
* Capsules *i* and *i+2* hang off the two ends of link *i+1*. If that link is shorter than their two radii
  added up, they overlap whatever the joints do. On the UR5 this is true for the short, fat wrist.

Every other pair is checked. A test samples random configurations to confirm the skipped pairs are exactly
the ones that always touch.

**The floor.** The arm is mounted on a table at `z = 0`. The base and shoulder capsules sit on it by design:
joint 1 only spins them about the vertical axis, so their height never changes, and they are never checked
against it. `ShapeCollisionManager(robot, shapes, floor_z=None, self_collision=False)` switches the floor and
self-collision off if you want to experiment without them.

**Why exact distances instead of a few points per link?** An earlier version tested 11 points along each
link, and a thin obstacle slipped between them. Exactness at a single configuration is cheap. What remains
approximate is the **edge** between two configurations (next section).

---

## 5. Discrete vs Continuous Collision Checking

### Discrete Collision Checking

Check only the endpoints:

$$
q_1, q_2
$$

Problem:

* Robot may collide *between* them

```
q1 ●────────● q2   (collision missed)
```

---

### Continuous Collision Checking (CCD)

Check the **swept volume** between configurations:

$$
q(t) = (1 - t) q_1 + t q_2, \quad t \in [0, 1]
$$

This guarantees:

* No missed collisions
* Higher computational cost

> Industrial systems increasingly rely on CCD.

---

## 6. Edge Validity vs State Validity

Planners check two things:

### State validity

$$
\text{isValid}(q)
$$

Used for:

* Sampling
* Tree expansion

### Edge validity

$$
\text{isValid}(q_1 \rightarrow q_2)
$$

Used for:

* Connecting nodes
* Path smoothing

This distinction matters later for trajectory generation.

---

## 7. Collision Checking APIs in Real Systems

### MoveIt

* Uses FCL (Flexible Collision Library)
* Maintains a planning scene
* Separates:

  * Robot state
  * World state

### OMPL

* Planner-agnostic
* Expects a user-defined validity checker:

```cpp
bool isStateValid(q)
```

> OMPL does not know what a robot is.
> You teach it.

---

## 8. Resolution, Interpolation, and Lies

Checking a *single* configuration can be exact (this repo's is, up to floating point). Checking the *motion*
between two configurations is not. The planner tests a finite number of intermediate configurations along
the edge, and anything that happens between two of them is never seen.

Tradeoffs:

* More interpolation → safer → slower
* Less interpolation → faster → riskier

This leads to:

* False negatives (missed collisions)
* Rarely, false positives

> Planning is probabilistically correct, not perfect.

---

## 9. Why This Shapes Planner Design

Collision checking cost determines:

* Step size
* Planner choice (RRT vs PRM)
* Shortcutting aggressiveness

Planners are designed to:

* Minimize collision checks
* Reuse validity results

This is why:

* Sampling-based planners win
* Exact planners lose

---

## 10. What Collision Checking Does *Not* Do

Collision checking does **not**:

* Enforce smoothness
* Enforce velocity limits
* Enforce acceleration limits
* Decide timing

It only answers:

> “Is this configuration or motion allowed geometrically?”

---

## 11. Takeaway

> Motion planning is a search problem.
> Collision checking defines the search space.

If collision checking is slow or wrong:

* Planning fails
* Or worse — looks correct but isn’t

---

## 12. What Comes Next

Now that we know:

* What space we plan in
* How we mark forbidden regions

The next question is inevitable:

> How do we move through this space efficiently?

---

## Run it

Inspect [`core/collision_manager.py`](../core/collision_manager.py) alongside the collision demo [`demos/04_collision_checking.py`](../demos/04_collision_checking.py), which places boxes, spheres, and cylinders around start, goal, and path waypoints and logs every capsule intersection:

```bash
python demos/04_collision_checking.py
# Or non-interactively (CI / headless):
python demos/04_collision_checking.py --headless
```

> [!TIP]
> **Break it.** Run each one-line tweak below against `ShapeCollisionManager` to see how subtle configuration choices create false negatives.
>
> 1. **Change:** Construct `ShapeCollisionManager(robot, shapes=[sphere], link_radii=np.zeros(8))` while placing a `0.01 m` sphere `0.03 m` off the end-effector bone at `q = [0.0, -1.2, 1.2, -1.57, -1.57, 0.0]`. **Predict:** Does a zero-radius centerline catch an obstacle grazing the UR5 wrist skin? **Then run:**
>    ```bash
>    python -c '
>    import numpy as np
>    from core.robot_model import UR5RobotModel
>    from core.collision_manager import ShapeCollisionManager, Sphere
>    robot = UR5RobotModel()
>    q = np.array([0.0, -1.2, 1.2, -1.57, -1.57, 0.0])
>    sphere = Sphere(robot.fk(q)[:3, 3] + np.array([0.03, 0.0, 0.0]), radius=0.01)
>    print("real radii:", ShapeCollisionManager(robot, [sphere]).in_collision(q))
>    print("zero radii:", ShapeCollisionManager(robot, [sphere], link_radii=np.zeros(8)).in_collision(q))
>    '
>    ```
>    **You should see:** `real radii: True` and `zero radii: False` — shrinking the capsules to zero lets objects thinner than the physical wrist clip the robot undetected.
>
> 2. **Change:** Pass `floor_z=None` when testing `q_low = [0.0, 0.6, 0.3, -1.57, -1.57, 0.0]`, where FK puts the end-effector at `z ≈ -0.583 m`. **Predict:** Does disabling `floor_z` turn an illegal underground pose valid? **Then run:**
>    ```bash
>    python -c '
>    import numpy as np
>    from core.robot_model import UR5RobotModel
>    from core.collision_manager import ShapeCollisionManager
>    robot = UR5RobotModel()
>    q_low = np.array([0.0, 0.6, 0.3, -1.57, -1.57, 0.0])
>    print("default floor_z=0.0:", ShapeCollisionManager(robot).in_collision(q_low))
>    print("floor_z=None:", ShapeCollisionManager(robot, floor_z=None).in_collision(q_low))
>    '
>    ```
>    **You should see:** `default floor_z=0.0: True` and `floor_z=None: False` — turning off the floor lets planners route the arm half a meter beneath the table.

---

## Check yourself

Complete [`exercises/ch04_collision_checking.py`](../exercises/ch04_collision_checking.py) (`capsule_sphere_clearance()`), then verify your implementation against the unit suite:

```bash
python -m exercises check 04
```

<details>
<summary>1. Why does collision checking usually account for ~90% of a sampling-based planner's runtime?</summary>

Tree lookup and interpolation are cheap vector math, while every sampled state and every discretized sample along every candidate edge must run forward kinematics and test all arm link capsules against all scene obstacles plus non-adjacent link pairs.
</details>

<details>
<summary>2. Why can an obstacle still collide with the real arm even when every capsule centerline is clear of the obstacle's center?</summary>

Because links have nonzero physical thickness (`link_radii` in `ShapeCollisionManager`): overlap happens whenever segment-to-obstacle distance drops below `capsule_radius + obstacle_margin`, not only when the centerline itself pierces the shape.
</details>

<details>
<summary>3. If `is_valid(q1)` and `is_valid(q2)` are both `True`, does that mean the straight edge `q1 -> q2` is safe?</summary>

No. A thin obstacle or joint-swept region can sit between `q1` and `q2`; edge validity requires checking interpolated points finely enough (or using continuous collision checking) so nothing slips between consecutive samples.
</details>

<details>
<summary>4. Why does MoveIt prefer hierarchical/broad-phase checks before exact geometry tests?</summary>

Bounding volumes (AABBs/spheres) reject obvious non-collisions in nanoseconds so exact mesh or capsule math only runs on link-obstacle pairs that are close enough to possibly touch.
</details>

---

## Exercises

1. **Break it: shrink the capsules.** Build `ShapeCollisionManager(robot, shapes, link_radii=np.zeros(8))`, so the
   arm is just its center lines. Run `demos/04_collision_checking.py` with that change, or plan around a sphere.
   Where does the planned arm now visibly pass through obstacles, and why can a planner "succeed" with a
   wrong robot model? What would you add to the radii to stay safe despite small modelling errors?

2. **Add a shape the minimal way.** Subclass `CollisionShape` and implement only `distance_to_points` for a
   vertical **capsule obstacle** (a pole with rounded ends). Hint: it is the distance to its axis segment,
   minus its radius. Write a test that puts the pole against the *middle* of the upper arm (far from both of
   the link's end points) and checks that `in_collision` catches it. Then add `bounds()` and measure how much
   faster `in_collision` gets for configurations far from the pole.

3. **Why raise instead of saying "collision"?** `in_collision` lets errors (a bug in a shape, bad input)
   propagate. An older version caught every exception and returned `True` ("assume collision, to be safe").
   Give a scenario where that hides a bug: the planner silently fails, or treats a typo as a wall. Give one
   where crashing mid-execution would be worse. Where in a real robot stack should the "fail safe" decision
   live?

4. **Resolution and false negatives.** The edge validity check interpolates between `q1` and `q2` at a fixed
   step size. Construct a test case (two configs and an obstacle) where a step size of `0.1` rad misses a
   collision that a step size of `0.01` rad catches. What is the maximum obstacle "width" (in C-space radians)
   that can be missed at a given step size, and how does this relate to the robot's link geometry in workspace?

---

**Previous:** [03 Inverse Kinematics vs Motion Planning](03_ik_vs_planning.md) · **Next:** [05 Sampling-Based Planning](05_sampling_based_planning.md)
