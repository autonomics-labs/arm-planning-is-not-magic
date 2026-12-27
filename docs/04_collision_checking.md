# Collision Checking (The Real Core of Motion Planning)

> Planning is easy.
> **Collision checking is the hard part.**

## At a glance

- You will explain why collision checking runs in configuration space and is usually the largest single cost of planning.
- You will compare discrete point-and-edge sampling vs. continuous checking and capsule-based distance queries.
- You will compute capsule-to-sphere clearance in [`exercises/ch04_collision_checking.py`](../exercises/ch04_collision_checking.py) and predict false negatives caused by missing radii or disabled checks.
- **Time:** ~25 min reading. **Prerequisites:** [03 IK vs Planning](03_ik_vs_planning.md).

[Watch the 45-second clip](https://autonomics-labs.github.io/arm-planning-videos/#04-collision-checking): *Collision checking and tunnelling*, narrated, with captions.

---

## 1. What Does “Collision” Mean for a Robot Arm?

A robot arm is not a point.
It is a **collection of rigid bodies** connected by joints.

A configuration $`q`$ is **valid** if:

* No link intersects the environment
* No link intersects another link (self-collision)
* No joint limit is violated

Formally:

```math
q \in \mathcal{C}_{free}
```

Otherwise:

```math
q \in \mathcal{C}_{obs}
```

> Collision checking is a *predicate*:
>
> **Is this configuration allowed? Yes or no.**

---

## 2. Collision Checking Happens in C-Space (Always)

One point in C-space is the whole robot, and every obstacle carves out a forbidden region there, usually a strange
shape ([chapter 01](01_configuration_space.md) shows how). So collision checking answers one question: *does this
point lie inside a forbidden region?*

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
| Nearest neighbor       | moderate (usually; see [A3](A3_nearest_neighbours.md) for big trees) |
| **Collision checking** | **dominant** (usually) |

> Fast collision checking matters more than clever planning logic.

---

## 4. Types of Collision Checking

### 4.1 Self-Collision

* Link–link intersections
* Often precomputed as a **self-collision matrix**
* Adjacent links are usually ignored

Why this matters:

* Self-collision constraints are *configuration dependent*
* They dramatically shrink $`\mathcal{C}_{free}`$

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

*What to notice: each UR5 link is a capsule around its bone segment, plus short capsules over the joint housings (orange); together they enclose Universal Robots' collision mesh; negative clearance signals overlap, and the smallest clearance across all capsules measures proximity to collision.*

### 4.3 How this repo does it: capsules and distances

Open [`core/collision_manager.py`](../core/collision_manager.py). One idea runs the whole file:

> The robot is a chain of **capsules** (a line segment with a radius, like a sausage): 8 capsules spanning
> the 9 points of the UR5's collision skeleton, plus 6 short capsules over the joint housings, where the real
> arm bulges out past the chain (the elbow and the wrists). Together they enclose Universal Robots' own collision
> mesh of every link, and a test checks every vertex (`tests/test_ur5_meshes.py`).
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

* **Broadphase, then narrowphase.** First compare cheap axis-aligned bounding boxes (AABBs) and drop every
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

```math
q_1, q_2
```

Problem:

* Robot may collide *between* them

```
q1 ●────────● q2   (collision missed)
```

---

### Continuous Collision Checking (CCD)

Reason about the **whole motion** between configurations, not samples of it:

```math
q(s) = (1 - s) q_1 + s q_2, \quad s \in [0, 1]
```

Done exactly, or conservatively with bounds on how far any point of the robot can move per radian (Schwarzer, Saha
& Latombe 2005), it:

* Cannot miss a collision *of the model* (it is only as safe as the shapes it checks: see the quiz on capsules below)
* Costs more per edge

Most planners, including MoveIt's OMPL pipeline and this repo, still check edges discretely at a fixed resolution. In OMPL that resolution is the *longest valid segment*, a fraction of the space's largest extent (MoveIt's `longest_valid_segment_fraction`); its default of 1 % is about 0.3 rad on the UR5, coarse enough to clip a slab, so `planners/ompl.py` sets it to 0.05 rad.

---

## 6. Edge Validity vs State Validity

Planners check two things:

### State validity

```math
\text{isValid}(q)
```

Is this one configuration allowed? Used for:

* Samples and PRM milestones
* The start and the goal

### Edge validity

```math
\text{isValid}(q_1 \rightarrow q_2)
```

Is the straight motion between two configurations allowed? Used for:

* Every tree extension (checking only the new node is exactly the tunnelling bug above)
* Roadmap connections
* Shortcuts during path smoothing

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

This leads to false negatives: an edge reported free that actually clips an obstacle between two samples. (The
other sources are the model's shape: a capsule thinner than the real link causes false negatives, and one fatter
causes false positives. This repo's capsules enclose the real links, so they only cause the second kind.)

> Resolution is a tradeoff you choose, not a guarantee: a returned path is only as safe as the edge step it was
> checked at. The answer is deterministic: the same edge at the same step gets the same verdict every time.

<edge-tunnel data-preset="chapter04" data-edge-step="0.50"><em>Interactive widget: on the course website, drag <code>edge_step</code> from 0.05 to 0.50 rad and watch a coarse check step right over a thin wall. Without JavaScript, the thin-wall experiment in <a href="../notebooks/04_collision_checking.ipynb">notebook 04</a> shows the same thing.</em></edge-tunnel>
*What to notice: at `edge_step = 0.50` rad all 5 samples are free, so the check passes an edge that cuts through the wall; at 0.40 rad a sample already lands inside it. Which order finds the hit first depends on where the wall sits along the edge: at 0.05 rad Bisection needs 7 checks against Sequential's 11, at 0.20 rad it needs 7 against 4.*

---

## 9. Why This Shapes Planner Design

Collision checking cost determines:

* Step size
* Planner choice (RRT vs PRM)
* Shortcutting aggressiveness

Planners are designed to:

* Minimize collision checks
* Reuse validity results

This is also why sampling-based planners beat exact planners in high dimensions. Exact planners must build an
explicit model of $`\mathcal{C}_{obs}`$, whose complexity grows exponentially with the number of joints. Sampling-based
planners need nothing more than the yes-or-no collision checker, and try to ask it as few questions as possible.

---

## 10. What Collision Checking Does *Not* Do

It only answers whether a configuration or motion is allowed geometrically. Smoothness
([chapter 06](06_path_smoothing.md)), speed limits and timing ([chapter 07](07_path_vs_trajectory.md)) are not its job.

---

## 11. Takeaway

> Motion planning is a search problem.
> Collision checking defines the search space.

If collision checking is slow or wrong:

* Planning fails
* Or worse — looks correct but isn’t

---

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/04_collision_checking.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/04_collision_checking.ipynb) *(the first visit downloads about 55 MB)*

Notebook 04 builds the UR5's 8 capsules from the URDF, measures segment-to-shape distances, checks self-collision
pairs and the floor, then breaks it: zero capsule radii and a coarse edge check that tunnels through a thin wall.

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
>    print("model radii:", ShapeCollisionManager(robot, [sphere]).in_collision(q))
>    print("zero radii:", ShapeCollisionManager(robot, [sphere], link_radii=np.zeros(8)).in_collision(q))
>    '
>    ```
>    **You should see:** `model radii: True` and `zero radii: False` — shrinking the capsules to zero lets objects thinner than the physical wrist clip the robot undetected.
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

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Why is collision checking usually the largest single cost of a sampling-based planner?</strong></summary>

**Because every sample and every edge needs it, and each check is real geometry.** Tree lookup and interpolation are
cheap vector math, while every sampled state and every discretized point along every candidate edge runs forward
kinematics and tests all link capsules against all obstacles, the floor and non-adjacent link pairs. On demo 00's scene
it takes about 70–95 % of the time for this repo's RRT and RRT-Connect, but only about a quarter for Lazy PRM, which
checks few edges; in very big trees nearest-neighbour search can overtake it ([appendix A3](A3_nearest_neighbours.md)).

</details>

<details>
<summary><strong>Can the arm hit an obstacle even when every capsule's centre line is clear of it?</strong></summary>

**Yes.** Links have thickness (`link_radii` in `ShapeCollisionManager`): a capsule touches a shape as soon as the distance
from its axis segment to the shape's surface drops to the capsule radius, long before the centre line itself pierces it.

</details>

<details>
<summary><strong>If every sampled point on an edge is collision-free, is the edge collision-free?</strong></summary>

**No.** The arm can tunnel through a thin obstacle between two samples. A joint step of 0.1 rad moves the tool up to about 8.5 cm at the UR5's full reach, so an edge is only as safe as its check resolution. Check finely enough that nothing fits between two samples, or use continuous collision checking.

</details>

<details>
<summary><strong>Are capsules an exact model of the links?</strong></summary>

**No, an approximation, and a deliberately conservative one.** Every capsule is sized so that, together, they enclose Universal Robots' own collision mesh of each link, and a test checks every mesh vertex. So the checker can report a collision the real arm would not have (207 of 10,000 random poses in demo 00's scene), but it does not miss one (0 of 10,000, checked against the meshes with FCL). A capsule that is too thin *can* miss: this chapter used to have exactly that bug ([#86](https://github.com/autonomics-labs/arm-planning-is-not-magic/issues/86)).

</details>

<details>
<summary><strong>Why check the floor and self-collision, not just obstacles?</strong></summary>

**Because they forbid most of joint space.** On this UR5, about 70 % of uniformly sampled configurations are invalid with no obstacles at all, from the floor and self-collision alone (chapter 05).

</details>

<details>
<summary><strong>Can the broadphase (bounding boxes) change the answer?</strong></summary>

**No.** It only skips pairs whose boxes don't overlap, which can't touch. The exact distance still decides every pair that is left, so it saves time without changing the result. That is why MoveIt, like this repo, runs a cheap broadphase before any exact test.

</details>

---

## Exercises

1. **Add a shape the minimal way.** Subclass `CollisionShape` and implement only `distance_to_points` for a
   vertical **capsule obstacle** (a pole with rounded ends). Hint: it is the distance to its axis segment,
   minus its radius. Write a test that puts the pole against the *middle* of the upper arm (far from both of
   the link's end points) and checks that `in_collision` catches it. Then add `bounds()` and measure how much
   faster `in_collision` gets for configurations far from the pole.

2. **Why raise instead of saying "collision"?** `in_collision` lets errors (a bug in a shape, bad input)
   propagate. An older version caught every exception and returned `True` ("assume collision, to be safe").
   Give a scenario where that hides a bug: the planner silently fails, or treats a typo as a wall. Give one
   where crashing mid-execution would be worse. Where in a real robot stack should the "fail safe" decision
   live?

3. **Margins on the radii.** Break it 1 shows a zero radius letting a thin obstacle through. Real links also differ
   from their model. This repo's capsules enclose UR's meshes, but a real cell adds a gripper, cables and calibration
   error. What would you add to `link_radii` to stay safe despite
   small modelling errors, and what does a bigger margin cost the planner in a narrow passage?

---

**Previous:** [03 Inverse Kinematics vs Motion Planning](03_ik_vs_planning.md) · **Next:** [05 Sampling-Based Planning](05_sampling_based_planning.md)
