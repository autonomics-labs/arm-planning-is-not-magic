# Glossary

> Every term the course uses, in one plain sentence, with the chapter that teaches it properly.

Read a chapter first and come back here when a word stops you. The definitions are short on purpose: the
linked chapter has the picture, the maths and a "Break it" experiment for each idea.

| Term | In one sentence | Taught in |
|---|---|---|
| **AABB (axis-aligned bounding box)** | The smallest box with edges parallel to the world axes around a shape; two AABBs that don't overlap prove their shapes can't touch, which is what the broadphase uses. | [04 Collision checking](04_collision_checking.md) |
| **Asymptotic optimality** | A planner is asymptotically optimal if, given more and more samples, its path's cost (here, its length) converges to the optimal one with probability one (RRT\* is, when its rewiring radius shrinks like (log n / n)^(1/d) so the number of neighbours still grows like log n; plain RRT is not, and neither is this repo's fixed-radius `rrt_star`; Karaman & Frazzoli 2011). | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Bang-bang (bang-coast-bang)** | A profile that uses maximum acceleration, then (optionally) cruises at maximum speed, then maximum deceleration: the fastest rest-to-rest motion under velocity and acceleration limits. | [07 Path vs trajectory](07_path_vs_trajectory.md) |
| **Broadphase** | A cheap first pass of collision checking that compares bounding boxes and discards every link–obstacle pair that is clearly far apart. | [04 Collision checking](04_collision_checking.md) |
| **Capsule** | A cylinder with rounded ends (a line segment plus a radius), the shape this repo uses for each robot link because its distance to anything is cheap to compute. | [04 Collision checking](04_collision_checking.md) |
| **C-obstacle** | The set of configurations in which the robot touches an obstacle: one small object in the room can block a large region of C-space. | [01 Configuration space](01_configuration_space.md) |
| **Collision checking** | Answering "does the robot touch anything at this configuration?", the question a planner asks thousands of times and usually its biggest cost. | [04 Collision checking](04_collision_checking.md) |
| **Configuration (q)** | One value for every joint, for example six angles for the UR5: everything needed to know where every part of the arm is. | [01 Configuration space](01_configuration_space.md) |
| **Configuration space (C-space)** | The space of all configurations, one axis per joint, where the robot is a single point and planning becomes finding a continuous curve between two points that stays in free space. | [01 Configuration space](01_configuration_space.md) |
| **Controllable set** | In TOPP-RA, the range of path speeds (strictly, of ṡ²) at a gridpoint from which the robot can still finish the path within every limit. TOPP-RA computes these backward from the end, then drives forward as fast as each set allows. | [08 TOPP-RA](08_toppra.md) |
| **Damped least squares** | A way to invert the Jacobian that adds a small damping term, so joint velocities stay bounded near a singularity instead of exploding. | [02 Forward kinematics](02_forward_kinematics.md) |
| **Degrees of freedom (DOF)** | The number of independent joints, and so the number of C-space dimensions (six for the UR5). | [01 Configuration space](01_configuration_space.md) |
| **DH (Denavit–Hartenberg) parameters** | Four numbers per joint (link length, link twist, offset, joint angle) that describe a serial chain; a classic alternative to reading the chain from the URDF. | [03 IK vs planning](03_ik_vs_planning.md) |
| **Edge checking / edge resolution** | Checking a straight move between two configurations by testing points along it; the spacing between those points is the edge resolution. | [04 Collision checking](04_collision_checking.md), used in [05](05_sampling_based_planning.md) |
| **End effector (tool frame)** | The frame at the tip of the arm, where a gripper or tool would be mounted, whose pose forward kinematics computes. | [02 Forward kinematics](02_forward_kinematics.md) |
| **Feedback** | The part of a controller that measures the error between where the joint is and where the plan says it should be, and corrects it. | [10 Controllers and execution](10_controllers_and_execution.md) |
| **Feedforward** | The part of a controller that applies what the plan already says it needs (velocity, torque) before any error appears. | [10 Controllers and execution](10_controllers_and_execution.md) |
| **Forward kinematics (FK)** | Computing where the arm's links and tool are in the room from the joint angles; always one exact answer. | [02 Forward kinematics](02_forward_kinematics.md) |
| **GNAT** | Geometric Near-neighbor Access Tree: a nearest-neighbour structure that needs only a distance function, and the one OMPL uses by default. | [A3 Nearest neighbours](A3_nearest_neighbours.md) |
| **Goal bias** | The fraction of samples an RRT aims straight at the goal instead of at a random configuration; a little speeds it up, too much makes it greedy. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Homogeneous transform** | A 4×4 matrix holding a rotation and a translation, so that chaining frames (base to link to tool) is one matrix product each. | [02 Forward kinematics](02_forward_kinematics.md) |
| **IK branch** | One of the different joint solutions that put the tool on the same pose (up to eight for the UR5: shoulder, elbow and wrist each flip). | [03 IK vs planning](03_ik_vs_planning.md) |
| **Inverse kinematics (IK)** | Finding joint angles that put the tool at a given pose: zero, one or several answers, and none of them says how to get there. | [03 IK vs planning](03_ik_vs_planning.md) |
| **Jacobian** | The matrix that turns joint velocities into tool velocity at the current configuration. | [02 Forward kinematics](02_forward_kinematics.md) |
| **Jerk** | How fast acceleration changes; limiting it gives smoother motion and less vibration. | [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md) |
| **Joint limits** | The minimum and maximum angle of each joint, which make C-space a bounded box. | [01 Configuration space](01_configuration_space.md) |
| **k-d tree** | A tree that splits points by one coordinate at a time, so a nearest-neighbour query only visits a few branches in low dimensions. | [A3 Nearest neighbours](A3_nearest_neighbours.md) |
| **Lazy PRM** | A PRM that builds its roadmap without checking edges and only checks the edges of a candidate path, skipping most collision checks. | [05 Sampling-based planning](05_sampling_based_planning.md); the code is `prm` in [`planners/scratch.py`](../planners/scratch.py) |
| **Linear program (LP)** | Optimising a linear objective under linear inequality constraints; TOPP-RA solves a tiny one at every gridpoint. | [A2 Seidel and linear programming](A2_seidel_and_linear_programming.md) |
| **Manipulability** | A single number (Yoshikawa's measure, from the Jacobian) for how freely the tool can move in every direction; it drops to zero at a singularity. | [02 Forward kinematics](02_forward_kinematics.md) |
| **Narrowphase** | The exact distance computation run only on the link–obstacle pairs the broadphase could not rule out. | [04 Collision checking](04_collision_checking.md) |
| **Nearest-neighbour search** | Finding the existing tree or roadmap node closest to a new sample, which every RRT iteration and every PRM connection does. | [A3 Nearest neighbours](A3_nearest_neighbours.md) |
| **OMPL** | The Open Motion Planning Library, the production planners (RRT, RRT-Connect, PRM and dozens more) that this course's from-scratch planners are compared against. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **OPW** | The Ortho-Parallel-Wrist family of closed-form IK solvers for 6-axis industrial arms with a spherical wrist; the UR5's offset wrist doesn't fit it, which is why this repo uses UR-specific IK. | [03 IK vs planning](03_ik_vs_planning.md) |
| **Path** | A geometric curve through C-space with no notion of time: it says where, never when. | [07 Path vs trajectory](07_path_vs_trajectory.md) |
| **Phase plane** | A plot of path speed against position along the path, where TOPP-RA's limits and its time-optimal profile become curves you can see. | [08 TOPP-RA](08_toppra.md) |
| **PRM (Probabilistic Roadmap)** | A planner that scatters random free configurations, links nearby ones into a reusable graph, then answers many queries with a graph search. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Probabilistic completeness** | The guarantee that, if a path exists, the chance a sampling planner has found it goes to one as it keeps sampling. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Reachable set** | In TOPP-RA's paper, the forward counterpart of the controllable set: the path speeds (ṡ²) you can get to at a gridpoint starting from the beginning of the path. | [08 TOPP-RA](08_toppra.md) |
| **Rewiring** | RRT\*'s step that gives nearby nodes a new parent when going through the new node makes their path shorter. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **RRT (Rapidly-exploring Random Tree)** | A planner that grows a tree from the start by repeatedly stepping from the nearest node toward a random sample. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **RRT-Connect** | RRT with two trees, one from the start and one from the goal, that greedily try to reach each other; usually the fastest to a first path. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **RRT\*** | RRT that also rewires its tree as it grows, so its path keeps getting shorter with more samples. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Ruckig** | A library that computes jerk-limited, time-optimal motions between two states in microseconds, fast enough to replan every control cycle. | [09 Ruckig vs TOPP-RA](09_ruckig_vs_toppra.md) |
| **SE(3) / SO(3)** | The set of all 3D poses (rotation plus translation) / of all 3D rotations; a homogeneous transform is an element of SE(3). | [02 Forward kinematics](02_forward_kinematics.md) |
| **Seidel's algorithm** | A short randomised algorithm that solves low-dimensional linear programs very fast, which is why TOPP-RA uses it. | [A2 Seidel and linear programming](A2_seidel_and_linear_programming.md) |
| **Self-collision** | The arm hitting itself, checked between every pair of links except those that touch in every configuration (neighbours, and here also the UR5's short wrist links). | [04 Collision checking](04_collision_checking.md) |
| **Shortcutting** | Smoothing a path by repeatedly picking two points on it and replacing the stretch between them with a straight line when that line is collision-free. | [06 Path smoothing](06_path_smoothing.md) |
| **Singularity** | A configuration where the arm loses the ability to move its tool in some direction, so small tool motions demand huge joint speeds. | [02 Forward kinematics](02_forward_kinematics.md) |
| **Spline** | A smooth curve through or near waypoints, used to round off a jagged path before timing it. | [06 Path smoothing](06_path_smoothing.md) |
| **Steering** | Moving from a tree node toward a sample by at most one step size, which gives the new node an RRT adds. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Time parameterization** | Turning a path into a trajectory by deciding how fast to move along it at every point, within velocity and acceleration limits. | [07 Path vs trajectory](07_path_vs_trajectory.md) |
| **TOPP-RA** | Time-Optimal Path Parameterization by Reachability Analysis: the fastest timing of a fixed path that respects joint velocity and acceleration limits (exactly at its gridpoints; slightly over between them on sharp corners, see chapter 08). | [08 TOPP-RA](08_toppra.md) |
| **Tracking error** | How far the real joint is from where the trajectory says it should be at that instant. | [10 Controllers and execution](10_controllers_and_execution.md) |
| **Trajectory** | A path with timing: a position (and so a velocity and acceleration) for every instant. | [07 Path vs trajectory](07_path_vs_trajectory.md) |
| **Trajectory optimization** | Improving a whole trajectory at once by minimising a cost (length, smoothness, clearance) with a numerical solver, instead of sampling. | [A1 Ceres and trajectory optimization](A1_ceres_and_trajectory_optimization.md) |
| **Tunnelling** | Missing a thin obstacle because edge checking tested points on both sides of it and none inside. | [04 Collision checking](04_collision_checking.md), used in [05](05_sampling_based_planning.md) |
| **Twist** | A 6-vector of angular and linear velocity of a frame, which the Jacobian maps joint velocities to. | [02 Forward kinematics](02_forward_kinematics.md) |
| **URDF** | The XML file that describes a robot's links, joints, limits and shapes; here `robots/ur5/ur5.urdf` is the one source for FK, IK, collision and the 3D view. | [02 Forward kinematics](02_forward_kinematics.md) |
| **Voronoi bias** | Why RRT explores so well: nodes on the frontier own the largest empty regions, so random samples pull the tree outward. | [05 Sampling-based planning](05_sampling_based_planning.md) |
| **Workspace** | The ordinary 3D room the robot moves in, where obstacles and the tool live, as opposed to C-space. (Textbooks also use "workspace" for the set of poses the tool can reach.) | [01 Configuration space](01_configuration_space.md) |

---

**Back to:** [the course map](../README.md#course-map)
