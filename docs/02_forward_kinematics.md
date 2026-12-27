# Forward Kinematics, URDF Chains, and the Jacobian

> Forward kinematics answers the easy geometric question: given the joint angles, where is every link of the robot?
>
> The Jacobian answers the next one: if I nudge those joints right now, which way does the hand move—and when does it get stuck?

## At a glance

- You will trace how `URDFKinematics` composes $`4 \times 4`$ homogeneous transforms along `robots/ur5/ur5.urdf` into link poses and 9-point collision skeletons.
- You will build the $`6 \times 6`$ geometric Jacobian $`J(q)`$ in 10 lines of NumPy and measure Yoshikawa manipulability $`w(q)`$.
- You will predict where wrist, elbow, and shoulder singularities occur and why Damped Least Squares prevents joint-velocity blow-up.
- **Time:** ~25 min reading + ~20 min notebook. **Prerequisites:** [01 Configuration Space](01_configuration_space.md),
  plus matrix multiplication, the transpose and the cross product. To refresh them, see 3Blue1Brown's *Essence of
  linear algebra* lessons on [matrix multiplication](https://www.3blue1brown.com/lessons/matrix-multiplication), [inverse matrices](https://www.3blue1brown.com/lessons/inverse-matrices)
  and [cross products](https://www.3blue1brown.com/lessons/cross-products). None of them covers the transpose: for it,
  the short [Transpose](https://en.wikipedia.org/wiki/Transpose) article gives the definition and its rules. This chapter
  uses it to write a column vector ([x, y, z]ᵀ), to undo a rotation (R⁻¹ = Rᵀ), and in J Jᵀ. The [glossary](glossary.md) gives the transpose, the cross product, rank,
  singular values and the condition number in one line each.

In [Chapter 1](01_configuration_space.md), forward kinematics was a black box $`f : \mathcal{C} \rightarrow \mathcal{W}`$. Here we open that box, inspect the exact `robots/ur5/ur5.urdf` chain used throughout this repository, and differentiate it into the **geometric Jacobian** so we can measure manipulability and see why robot arms lose degrees of freedom at singularities.

* Code in this repo: [`core/kinematics/urdf_kinematics.py`](../core/kinematics/urdf_kinematics.py), [`core/robot_model.py`](../core/robot_model.py), [`robots/ur5/ur5.urdf`](../robots/ur5/ur5.urdf)

[Watch the 36-second clip](https://autonomics-labs.github.io/arm-planning-videos/#02-forward-kinematics): *The Jacobian: what the elbow singularity costs*, narrated, with captions.

---

## 1. Why Forward Kinematics Comes First

Every stage of the motion-planning pipeline depends on forward kinematics (FK):

* **Inverse kinematics** ([Chapter 3](03_ik_vs_planning.md)) checks every candidate solution against FK to verify it actually reaches the target pose.
* **Collision checking** ([Chapter 4](04_collision_checking.md)) places protective capsules (padded cylinders with rounded ends) along the link positions computed by FK.
* **Visualization** places every 3D link mesh at its FK transform.
* **Velocity control and numerical IK** differentiate FK with respect to joint angles to get the **Jacobian**.

If FK disagrees with the rest of the pipeline—even by a few centimeters—every downstream module silently solves the wrong problem. That is why this repository parses **one** URDF file once and shares its joint frames across FK, analytic IK, collision proxies, and the 3D viewer.

---

## 2. Homogeneous Transforms ($`SE(3)`$)

A 3D link pose has two parts: a $`3 \times 3`$ rotation matrix $`R \in SO(3)`$ (orientation; $`SO(3)`$ is just the name for the set of all 3D rotation matrices) and a 3D vector $`p \in \mathbb{R}^3`$ (position). We pack both into a single $`4 \times 4`$ **homogeneous transformation matrix** $`T \in SE(3)`$ (the set of all rigid-body poses: a rotation plus a translation):

```math
T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}, \qquad
T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0 & 1 \end{bmatrix}
```

Why bother with the extra `[0, 0, 0, 1]` bottom row? Because transforming a point $`x = [x_x, x_y, x_z, 1]^T`$ and composing frame transitions $`A \rightarrow B \rightarrow C`$ both collapse into plain matrix multiplication:

```math
T_{A,C} = T_{A,B}\,T_{B,C} =
\begin{bmatrix} R_{A,B} R_{B,C} & R_{A,B} p_{B,C} + p_{A,B} \\ 0 & 1 \end{bmatrix}
```

Notice that $`T_{A,B}`$ rotates $`p_{B,C}`$ into frame $`A`$ before adding $`p_{A,B}`$. Order matters: $`T_{A,B} T_{B,C} \neq T_{B,C} T_{A,B}`$.

### Rotations in URDF: `rpy` and Joint `axis`

In URDF files, every joint defines two things:

First, a static `<origin xyz="..." rpy="..."/>` transform takes the parent link to the joint frame. URDF's `rpy` (roll, pitch, yaw) are **fixed-axis** angles: rotate about the fixed $`x`$ by roll, then the fixed $`y`$ by pitch, then the fixed $`z`$ by yaw (extrinsic X-Y-Z, which is the same rotation as intrinsic Z-Y'-X''). As a matrix, $`R = R_z(\text{yaw})\,R_y(\text{pitch})\,R_x(\text{roll})`$ (`_rpy_to_matrix` in `core/kinematics/urdf_kinematics.py`):

```math
R(\text{roll}, \text{pitch}, \text{yaw}) = R_z(\text{yaw})\,R_y(\text{pitch})\,R_x(\text{roll})
```

Second, a revolute `<axis xyz="..."/>` unit vector $`\hat{a}`$ is the axis that joint $`i`$ rotates about, by angle $`q_i`$. **Rodrigues' rotation formula** (`_axis_rotation`) gives that rotation:

```math
R(\hat{a}, q_i) = I + \sin(q_i)\,[\hat{a}]_\times + (1 - \cos q_i)\,(\hat{a}\hat{a}^T - I)
```

where $`[\hat{a}]_\times v = \hat{a} \times v`$.

Combining the static origin with the joint rotation gives the single-joint transform:

```math
T_{i-1,i}(q_i) = T_{\text{origin}, i}
\begin{bmatrix} R(\hat{a}_i, q_i) & 0 \\ 0 & 1 \end{bmatrix}
```

---

## 3. Walking the UR5 URDF Chain

Multiply those six single-joint transforms down the chain and finish with the fixed tool flange (`ee_fixed_joint`):

```math
T_{0,\text{ee}}(q) = T_{0,1}(q_1)\,T_{1,2}(q_2)\,T_{2,3}(q_3)\,T_{3,4}(q_4)\,T_{4,5}(q_5)\,T_{5,6}(q_6)\,T_{\text{tool}}
```

Here are the exact joints parsed by `URDFKinematics` from [`robots/ur5/ur5.urdf`](../robots/ur5/ur5.urdf):

| # | Joint | Child link | Origin `xyz` [m] | Origin `rpy` [rad] | Axis | Limits [rad] |
|---|---|---|---|---|---|---|
| 1 | `shoulder_pan_joint` | `shoulder_link` | `[0, 0, 0.089159]` | `[0, 0, 0]` | `[0, 0, 1]` | `[-6.283185, 6.283185]` |
| 2 | `shoulder_lift_joint` | `upper_arm_link` | `[0, 0.13585, 0]` | `[0, 1.5707963, 0]` | `[0, 1, 0]` | `[-6.283185, 6.283185]` |
| 3 | `elbow_joint` | `forearm_link` | `[0, -0.1197, 0.425]` | `[0, 0, 0]` | `[0, 1, 0]` | `[-3.141593, 3.141593]` |
| 4 | `wrist_1_joint` | `wrist_1_link` | `[0, 0, 0.39225]` | `[0, 1.5707963, 0]` | `[0, 1, 0]` | `[-6.283185, 6.283185]` |
| 5 | `wrist_2_joint` | `wrist_2_link` | `[0, 0.09465, 0]` | `[0, 0, 0]` | `[0, 0, 1]` | `[-6.283185, 6.283185]` |
| 6 | `wrist_3_joint` | `wrist_3_link` | `[0, 0, 0.09465]` | `[0, 0, 0]` | `[0, 1, 0]` | `[-6.283185, 6.283185]` |
| — | `ee_fixed_joint` (fixed) | `ee_link` | `[0, 0.0823, 0]` | `[0, 0, 1.5707963]` | — | — |

Three subtle details in this table matter throughout the course:

1. **Zero configuration is horizontal, not upright.** Because `shoulder_lift_joint` has `rpy = [0, 1.5707963, 0]`, at $`q = 0`$ the upper arm ($`0.425\text{ m}`$) and forearm ($`0.39225\text{ m}`$) point along $`+x`$, while `wrist_1_joint` pitches another $`+90^\circ`$ so the final $`0.09465\text{ m}`$ link points straight down and ends $`5.5\text{ mm}`$ below the base frame ($`z = 0.089159 - 0.09465 = -0.005491\text{ m}`$).
2. **Literal RPY precision and lateral offset.** The URDF stores `1.5707963` (7 decimals, not `np.pi / 2`), and the shoulder, elbow, and wrist offsets leave a net lateral shift of $`0.13585 - 0.1197 + 0.09465 = 0.1108\text{ m}`$ from the base $`z`$-axis. Keeping the URDF as the single source of truth ensures FK and analytic IK agree to within a few `1e-15` (machine precision).
This is a teaching model, close to but not identical to a real UR5. Five of the six numbers in UR's DH table match ($`d_1 = 0.089159`$, $`a_2 = 0.425`$, $`a_3 = 0.39225`$, $`d_5 = 0.09465`$, $`d_6 = 0.0823\text{ m}`$), but the lateral offset is $`0.1108\text{ m}`$ here against the real $`d_4 = 0.10915\text{ m}`$, because `wrist_2_joint` sits at $`y = 0.09465`$ instead of $`0.093`$. The $`1.65\text{ mm}`$ difference is kept on purpose so FK, IK, capsules and fixtures stay consistent; use UR's calibrated values for a physical arm.

3. **Eight frames, nine collision points.** `robot.kinematics.link_transforms(q)` returns the 8 named frames (`base_link` through `ee_link`), while `robot.link_positions(q)` returns **9** points (`(9, 3)`): it inserts `upper_arm_end` right before the lateral step at `elbow_joint` so collision capsules follow the physical upper arm and elbow instead of cutting diagonally across space; a short extra capsule covers the elbow housing.

```python
import numpy as np
from core.robot_model import UR5RobotModel

robot = UR5RobotModel()
q = np.array([0.5, -1.0, 1.5, -0.7, 0.8, 0.2])

T_ee = robot.fk(q)                          # (4, 4) end-effector pose
frames = robot.kinematics.link_transforms(q) # dict of 8 named (4, 4) frames
pts = robot.link_positions(q)               # (9, 3) capsule endpoints
```

Under the hood, `URDFKinematics` precomputes `origin_rotation @ cross` and `origin_rotation @ (aa^T - I)` once at initialization so every collision check evaluates `sin(q)` and `cos(q)` once per joint instead of rebuilding $`4 \times 4`$ matrices from scratch.

<ur5-viewer data-preset="chapter02"><img src="assets/start_here_viser.png" alt="The UR5 in the viser viewer, a still image shown when the interactive 3D view cannot run"></ur5-viewer>

*Try it:* move the six joint sliders. The tool position in the readout is $`T_{0,\text{ee}}(q)`$ from above, computed from the same `robots/ur5/ur5.urdf` chain.
**What you're looking at:** Universal Robots' own UR5 meshes ([robots/ur5/meshes/NOTICE](../robots/ur5/meshes/NOTICE)), for display only.
Planning never sees them: collision checking uses the simple capsule model of [Chapter 4](04_collision_checking.md).
Those capsules are sized to enclose these meshes, so a planned path keeps the drawn arm clear of every obstacle.

---

## 4. From Positions to Velocities: The Geometric Jacobian

Suppose the joints move with angular velocities $`\dot{q} = [\dot{q}_1, \dots, \dot{q}_6]^T \in \mathbb{R}^6`$. How fast—and in what direction—does the end-effector move?

For small joint velocities, the relationship is linear:

```math
\mathcal{V} = \begin{bmatrix} v \\ \omega \end{bmatrix} = J(q)\,\dot{q}, \qquad J(q) \in \mathbb{R}^{6 \times 6}
```

Here $`v \in \mathbb{R}^3`$ is the linear velocity of `ee_link` origin $`p_{\text{ee}}`$ in world coordinates, $`\omega \in \mathbb{R}^3`$ is the end-effector's angular velocity in world coordinates, and $`J(q)`$ is the **geometric Jacobian**. (This is Siciliano et al.'s convention. Lynch & Park write twists as $`[\omega; v]`$, and their space Jacobian's $`v`$ is the velocity of the point at the base origin, so the matrices differ by a row swap and a change of reference point.)

You do not need symbolic partial derivatives to build $`J(q)`$. Think about what a single revolute joint $`i`$ does when all other joints are frozen ($`\dot{q}_j = 0`$ for $`j \neq i`$):

* Joint $`i`$ spins around a world-frame axis $`z_i = R_{0,i}(q)\,\hat{a}_i`$ passing through its frame origin $`p_i = T_{0,i}(q)_{[:3,3]}`$.
* Every point on the rigid subtree downstream of joint $`i`$—including $`p_{\text{ee}}`$—rotates with angular velocity $`\omega_i = z_i \dot{q}_i`$ and sweeps in a circle at linear velocity $`v_i = \omega_i \times (p_{\text{ee}} - p_i)`$.

Summing all six joints gives column $`i`$ of $`J(q)`$ directly:

```math
J_i(q) = \begin{bmatrix} z_i \times (p_{\text{ee}} - p_i) \\ z_i \end{bmatrix}
```

Ten lines of NumPy compute it from the exact frames `URDFKinematics` already gives us:

```python
def geometric_jacobian(kinematics, q):
    frames = kinematics.link_transforms(q)
    p_ee = frames["ee_link"][:3, 3]
    J = np.zeros((6, len(kinematics.joints)))
    for i, joint in enumerate(kinematics.joints):
        T = frames[joint.child]
        z_i = T[:3, :3] @ np.asarray(joint.axis)
        p_i = T[:3, 3]
        J[:3, i] = np.cross(z_i, p_ee - p_i)
        J[3:, i] = z_i
    return J
```

Why does $`R_{0,i}(q)\,\hat{a}_i`$ equal the world joint axis? Because $`T_{0,i}(q) = T_{0,i-1}(q)\,T_{\text{origin},i}\,T_{\text{rot}}(\hat{a}_i, q_i)`$, and a rotation about $`\hat{a}_i`$ leaves $`\hat{a}_i`$ unchanged ($`R(\hat{a}_i, q_i)\,\hat{a}_i = \hat{a}_i`$).

---

## 5. Manipulability and the Velocity Ellipsoid

What can the arm actually *do* from configuration $`q`$? Imagine spinning the joints with any velocity vector inside the unit ball $`\|\dot{q}\|_2 \le 1`$. Its image under $`J(q)`$ is a 6D **velocity ellipsoid** in task space.

Take the singular value decomposition (SVD). If the SVD is new to you, all you need here is this: any matrix maps the unit ball to an ellipsoid, and the SVD hands you that ellipsoid's axis directions and lengths (`np.linalg.svd` does the work):

```math
J(q) = U\,\Sigma\,V^T, \qquad \sigma_1 \ge \sigma_2 \ge \dots \ge \sigma_6 \ge 0
```

* The columns $`u_k`$ of $`U`$ are the principal directions of the ellipsoid in task space.
* The singular values $`\sigma_k`$ are the semi-axis lengths: how much end-effector speed you get per unit joint speed along $`u_k`$.
* **Yoshikawa's manipulability index** (Yoshikawa 1985) is proportional to the ellipsoid's volume (the volume is $`\frac{\pi^3}{6}\prod_k \sigma_k`$):

```math
w(q) = \sqrt{\det\bigl(J(q)\,J(q)^T\bigr)} = \prod_{k=1}^{6} \sigma_k
```

* **Condition number** $`\kappa(J) = \sigma_1 / \sigma_6`$ measures how lopsided the ellipsoid is ($`\kappa = 1`$ means equally nimble in every direction; $`\kappa \to \infty`$ means nearly stuck).

> **Honest caveat on units:** $`J`$ stacks linear velocity ($`\text{m/s}`$) above angular velocity ($`\text{rad/s}`$), so $`\sigma_k`$ and $`w(q)`$ depend on your choice of length unit (meters vs millimeters). In practice, people often inspect the translational $`3 \times 6`$ block $`J_v`$ and rotational $`3 \times 6`$ block $`J_\omega`$ separately, or scale lengths by a characteristic arm reach ($`\sim 0.8\text{ m}`$). Zero singular values, however, are unit-independent: rank loss is purely geometric.

---

## 6. Singularities: When the Arm Loses a Direction

A **kinematic singularity** occurs wherever $`\mathrm{rank}(J(q)) < 6`$, equivalently $`\sigma_6 = 0`$ and $`w(q) = 0`$. Geometrically, two or more joint axes collaborate so that some task-space direction $`u_6`$ receives zero velocity contribution from any joint.

When you try to command a small Cartesian twist along $`u_6`$ using $`\dot{q} = J(q)^{-1}\mathcal{V}`$, the required joint speeds blow up as $`1 / \sigma_6 \to \infty`$.

The UR5 has three classic singularity families—all of which show up directly in `URDFKinematics` and return merged branches in Chapter 3's `URKinematics`. (The math numbers joints $`q_1 \dots q_6`$ from 1; Python indexes `q[0]` … `q[5]` from 0, so $`q_5`$ below is `q[4]` in code.)

1. **Wrist singularity ($`q_5 = 0`$ or $`q_5 = \pm\pi`$):**
   `wrist_1_joint` and `wrist_3_joint` axes become parallel ($`z_4 = \pm z_6`$), so axes 2, 3, 4 and 6 are now all parallel. On a spherical wrist the two axes would coincide and opposite turns of wrist 1 and wrist 3 would cancel; on the UR5 they are $`0.09465\text{ m}`$ apart, so cancelling the rotation also needs the shoulder and elbow to move. The result is a one-parameter family of $`(q_2, q_3, q_4, q_6)`$ that all give the same pose (Hawkins 2013: $`q_6`$ becomes free; this is why Chapter 3's IK picks $`q_6`$ = `wrist_angle` there). The arm loses one instantaneous direction: mostly a rotation about $`z_4 \times z_5`$, coupled with a little translation because the wrist is offset.
2. **Elbow singularity ($`q_3 = 0`$ or $`q_3 = \pm\pi`$):**
   The upper arm and forearm are collinear (fully stretched out at $`q_3 = 0`$, or folded straight back at $`q_3 = \pm\pi`$). Moving the wrist point radially along the arm line is impossible without bending the elbow, so the full Jacobian $`J`$ drops to rank 5. The lost direction is mostly that radial translation; the wrist joints can still push the tool that way, but only by also turning it.
3. **Shoulder singularity (wrist-3 on the lateral-offset cylinder):**
   Because of this model's $`0.1108\text{ m}`$ lateral offset, the `wrist_3_link` origin (Hawkins' $`p_{05}`$; the UR5 has no true wrist centre, because its wrist axes do not intersect) always lies in a vertical plane $`0.1108\text{ m}`$ to the side of the base $`z`$-axis. So it can never cross that axis: it stays outside a cylinder of radius $`0.1108\text{ m}`$ and touches it only when its in-plane reach is zero, i.e. when $`a\sin\theta_s + b\sin(\theta_s + q_3) + d_5\sin\varphi = 0`$ (where $`a = 0.425`$, $`b = 0.39225`$, $`d_5 = 0.09465`$, $`\theta_s = q_2 + \text{pitch}_{\text{shoulder}}`$, and $`\varphi = \theta_s + q_3 + q_4 + \text{pitch}_{\text{wrist}}`$ is the combined arm pitch; $`\text{pitch}_{\text{shoulder}}`$ and $`\text{pitch}_{\text{wrist}}`$ are the fixed $`1.5707963\text{ rad}`$ pitches in the `rpy` of `shoulder_lift_joint` and `wrist_1_joint`). There the point lies in the vertical plane spanned by $`z_1`$ and $`z_2`$. Pushing perpendicular to the arm plane demands an infinite base spin $`\dot{q}_1`$, and the two shoulder-side IK branches merge.

### Taming Singularities: Damped Least Squares (Preview)

When using the Jacobian iteratively (for resolved-rate motion control or numerical IK), you never invert $`J`$ directly near a singularity. Instead, **Damped Least Squares (DLS)** adds a small damping parameter $`\lambda > 0`$:

```math
\dot{q}_{\text{DLS}} = J^T\bigl(J J^T + \lambda^2 I\bigr)^{-1}\,\mathcal{V}
```

In singular-value terms, DLS replaces $`1 / \sigma_k`$ with $`\sigma_k / (\sigma_k^2 + \lambda^2)`$. Far from singularities ($`\sigma_k \gg \lambda`$), it matches $`J^{-1}`$; at a singularity ($`\sigma_k = 0`$), the joint velocity smoothly drops to $`0`$ instead of exploding—trading a tiny tracking error for safe, finite joint speeds.

![UR5 8-frame chain vs 9-point skeleton alongside manipulability and Damped Least Squares across wrist singularities](figures/02_fk_jacobian.png)

*What to notice: on the left, the red triangle `upper_arm_end` turns the diagonal jump at the elbow into an exact right-angle step for collision capsules; on the right, Yoshikawa manipulability $`w(q)`$ drops to zero at $`q_5 \in \{-\pi, 0, \pi\}`$, undamped $`J^{-1}\mathcal{V}`$ spikes off the chart, and Damped Least Squares ($`\lambda = 0.08`$) stays bounded.*

<jacobian-ellipse data-q1="0.6" data-q2="1.2" data-lambda="0.05"><em>Interactive widget: on the course website, bend the UR5's elbow straight and watch the velocity ellipse flatten.</em></jacobian-ellipse>

*Try it:* the widget is the UR5's elbow plane, the upper arm and forearm as a 2-link arm with angles $`\theta_1 = -q_2`$ (shoulder) and $`\theta_2 = -q_3`$ (elbow): the URDF turns those joints the other way. Predict, then drag the elbow $`\theta_2`$ toward 0: the velocity ellipse flattens until the tool can't move straight out at all, the plain inverse asks for more joint speed than a UR5 joint has (its 3.15 rad/s limit is the dashed line), and Damped Least Squares stays bounded by giving up part of the asked speed. Raise $`\lambda`$ and read how much.

---

## 7. Common Pitfalls

* **Forgetting world-frame conversion:** $`J_i`$ requires $`z_i`$ and $`p_i`$ in the **same** base/world frame as $`p_{\text{ee}}`$, not in joint $`i`$'s local coordinates.
* **Dropping the fixed tool transform:** Using `wrist_3_link` instead of `ee_link` for $`p_{\text{ee}}`$ omits the `0.0823 m` flange offset and produces the wrong linear velocity $`v`$.
* **Confusing high manipulability with safety:** $`w(q) > 0`$ only says the Jacobian is well-conditioned locally; the pose can still violate joint limits or collide with the floor.
* **Inverting $`J`$ without damping:** Near $`q_5 \approx 0`$ or full extension, $`J^{-1}\mathcal{V}`$ creates violent joint spikes even for tiny Cartesian steps.

---

## 8. What Comes Next

You now have both directions of local kinematics:

* **Forward kinematics ($`q \mapsto T`$):** exact pose of every link from `robots/ur5/ur5.urdf`
* **Differential kinematics ($`\dot{q} \mapsto \mathcal{V}`$):** the geometric Jacobian, manipulability, and singularities

Next, we ask the global inverse question: given a target pose $`T_{\text{target}}`$, how do we find **all** joint configurations $`q`$ that reach it—and why is even exact IK still not motion planning?

## Run it

[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/02_forward_kinematics.ipynb) [![Run in your browser (beta)](https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white)](https://autonomics-labs.github.io/arm-planning-is-not-magic/lite/lab/index.html?path=notebooks/02_forward_kinematics.ipynb) *(the first visit downloads about 55 MB)*

```bash
pip install -e ".[notebooks]"   # once: Jupyter and the notebook extras
jupyter notebook notebooks/02_forward_kinematics.ipynb   # URDF chain, 3D frames, Jacobian & singularities
python demos/02_fk_jacobian.py              # sweep q5 through the wrist singularity: w(q), sigma_min, animated ellipse
python demos/02_fk_jacobian.py --headless   # terminal table only
```

The [companion notebook](../notebooks/02_forward_kinematics.ipynb) walks the URDF chain and the Jacobian step by step; the demo sweeps $`q_5`$ through the wrist singularity.

> [!TIP]
> **Break it.** Both snippets run directly on `UR5RobotModel`.
>
> 1. **Change:** Use `wrist_3_link` instead of `ee_link` as the reference point $`p_{\text{ee}}`$ when computing `geometric_jacobian`. **Predict:** Does the angular block $`J_\omega`$ change, and how far off is the linear block $`J_v`$? **Then run:** `python -c "import numpy as np; from core.robot_model import UR5RobotModel; r = UR5RobotModel(); k = r.kinematics; q = np.array([0.5,-1.0,1.5,-0.7,0.8,0.2]); f = k.link_transforms(q); jac = lambda n: np.vstack([np.column_stack([np.cross(f[j.child][:3,:3]@j.axis, f[n][:3,3]-f[j.child][:3,3]) for j in k.joints]), np.column_stack([f[j.child][:3,:3]@j.axis for j in k.joints])]); d = jac('ee_link') - jac('wrist_3_link'); print('linear diff [m/rad]:', round(float(np.max(np.abs(d[:3]))), 4), 'angular diff:', round(float(np.max(np.abs(d[3:]))), 4))"` **You should see:** `linear diff [m/rad]: 0.0781 angular diff: 0.0` — dropping `ee_fixed_joint` (`0.0823 m`) leaves angular velocity intact but corrupts linear velocity by up to `0.078 m/rad`.
> 2. **Change:** Remove damping (`lambda = 0`) and invert $`J(q)`$ directly with `np.linalg.solve` near a wrist singularity (`q[4] = 1e-4`), pushing `0.05` along the worst singular direction $`u_6`$. **Predict:** How fast do the joints try to spin compared to Damped Least Squares ($`\lambda = 0.05`$)? **Then run:** `python -c "import numpy as np; from core.robot_model import UR5RobotModel; r = UR5RobotModel(); k = r.kinematics; q = np.array([0.5,-1.0,1.5,-0.7,1e-4,0.2]); f = k.link_transforms(q); J = np.vstack([np.column_stack([np.cross(f[j.child][:3,:3]@j.axis, f['ee_link'][:3,3]-f[j.child][:3,3]) for j in k.joints]), np.column_stack([f[j.child][:3,:3]@j.axis for j in k.joints])]); u6 = np.linalg.svd(J)[0][:,-1]; tw = 0.05*u6; qd_raw = np.linalg.solve(J, tw); qd_dls = J.T @ np.linalg.solve(J@J.T + (0.05**2)*np.eye(6), tw); print('undamped [rad/s]:', round(float(np.linalg.norm(qd_raw)), 2), 'DLS [rad/s]:', round(float(np.linalg.norm(qd_dls)), 4))"` **You should see:** `undamped [rad/s]: 835.44 DLS [rad/s]: 0.0012` — undamped inversion explodes far past the UR5's `3.2 rad/s` wrist limit, while DLS smoothly stalls motion in the locked direction.

## Check yourself

Implement `geometric_jacobian()` in [`exercises/ch02_forward_kinematics.py`](../exercises/ch02_forward_kinematics.py) and run the checker:

```bash
python -m exercises check 02
```

## Check your understanding

Answer each question in your head first, then open it.

<details>
<summary><strong>Can forward kinematics ever give two answers?</strong></summary>

**No.** One configuration gives exactly one pose. The hard, many-answer direction is the inverse (chapter 03).

</details>

<details>
<summary><strong>At a singularity, can the arm still move?</strong></summary>

**Yes, but not in every direction.** The Jacobian loses rank, so some tool velocities need infinite joint speeds. The arm can still move along the directions it has left. Damped least squares trades a little accuracy for bounded joint speeds.

</details>

<details>
<summary><strong>Is the Jacobian a property of the robot, or of the configuration?</strong></summary>

**Of the configuration.** J(q) changes as the arm moves. It describes small motions around q only, which is why IK and control re-evaluate it every step.

</details>

<details>
<summary><strong>Does high manipulability mean the arm can push hard in every direction?</strong></summary>

**No.** Yoshikawa's measure is about *velocity*. The force ellipsoid is the inverse one: directions where the tool moves fast per unit joint speed are directions where it pushes weakly per unit joint torque.

</details>

## Exercises

1. **Build FK from scratch.** Read `robot.kinematics.joints` and `robot.kinematics.tool_transform`. Write your own loop that multiplies `4x4` origin and axis-rotation matrices from `base_link` to `ee_link` and verify that it agrees with `robot.fk(q)` to `< 1e-13` on 20 random configurations.
2. **Verify the Jacobian numerically.** Implement `geometric_jacobian(robot.kinematics, q)` and compare both its linear (`J[:3]`) and angular (`J[3:]`) blocks against central finite differences `(f(q + eps) - f(q - eps)) / (2 * eps)` with `eps = 1e-7`. (Hint: for the angular block, extract the skew-symmetric matrix $`(dR/dq_i)\,R^T`$.)
3. **Hunt all three singularities.** Start from `q = np.array([0.5, -1.0, 1.5, -0.7, 0.8, 0.2])` and compute `np.linalg.svd(J, compute_uv=False)` and Yoshikawa manipulability $`w(q)`$. Verify that setting `q[4] = 0` (wrist), `q[2] = 0` (elbow), or solving the shoulder condition drops $`\sigma_6`$ to machine zero (`< 1e-12`). Using the last left singular vector $`u_6`$ from `U, S, Vt = np.linalg.svd(J)`, inspect which Cartesian translation or rotation direction is lost in each case.
4. **Break it with undamped $`J^{-1}`$, then fix it with DLS.** Take `q` with `q[4] = 1e-4` (nearly singular wrist) and command a small rotational twist along the lost direction $`u_6`$. Compare `np.linalg.norm(np.linalg.solve(J, 0.1 * u6))` against damped least squares with $`\lambda = 0.05`$. How large does the undamped velocity spike get as `q[4] -> 0`?

<details>
<summary>Quick self-check answers (click to expand)</summary>

1. At $`q = 0`$, `robot.fk(np.zeros(6))[:3, 3]` is `[0.81725, 0.1931, -0.005491]` m. Any manual $`4 \times 4`$ chain using `joint.xyz`, `joint.rpy` (`Rz @ Ry @ Rx`), and `joint.axis` should match to `~1e-15`.
2. With `eps = 1e-7`, central finite differences match `geometric_jacobian` to roughly `1e-8`–`1e-9` across all 6 rows and 6 columns.
3. At `q = [0.5, -1.0, 1.5, -0.7, 0.8, 0.2]`, $`\sigma_6 \approx 0.209`$ and $`w(q) \approx 0.0707`$. At wrist (`q[4] = 0`), elbow (`q[2] = 0`), or shoulder singularity, $`\sigma_6 \lesssim 10^{-16}`$. At the wrist singularity, the angular part $`u_6[3:]`$ is perpendicular to the aligned `wrist_1`/`wrist_3` axes and `wrist_2` ($`z_4 \times z_5`$), with a nonzero linear component $`u_6[:3]`$ because the UR5 has an offset (non-spherical) wrist.
4. At `q[4] = 1e-4` and `0.1 * u6`, `np.linalg.solve(J, 0.1 * u6)` exceeds `1000 rad/s` (scaling as $`1/|q_5|`$), whereas DLS with $`\lambda = 0.05`$ stays tiny and bounded ($`\le 0.1 / (2\lambda) = 1\text{ rad/s}`$).

</details>

**Further reading:** Lynch & Park, *Modern Robotics* (2017), ch. 3–5 · Siciliano et al., *Robotics: Modelling, Planning and Control* (2009), §3.1–3.3 and §3.7 · T. Yoshikawa, "Manipulability of robotic mechanisms", *IJRR* 4(2), 1985 · Y. Nakamura & H. Hanafusa, *J. Dyn. Syst. Meas. Control* 108, 1986 and C. W. Wampler, *IEEE Trans. SMC* 16(1), 1986 (damped least squares) · [Hawkins (2013)](https://hdl.handle.net/1853/50782) for the UR singularities · the [URDF `<joint>` spec](http://wiki.ros.org/urdf/XML/joint).

---

**Previous:** [01 Configuration Space](01_configuration_space.md) · **Next:** [03 Inverse Kinematics (IK) vs Motion Planning](03_ik_vs_planning.md)
