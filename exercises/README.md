# Exercises: write the function, get instant feedback

Every chapter from 01 to 10 has one small file to edit. Each function you write is a real piece of a motion
planner, and the checks tell you right away whether it works.

| Chapter | Your file | You write |
|---|---|---|
| 01 Configuration space | `ch01_configuration_space.py` | `arm_hits_circle`: does ANY link of a 2-link arm touch an obstacle? |
| 02 Forward kinematics | `ch02_forward_kinematics.py` | `geometric_jacobian`: how each joint moves the end effector |
| 03 IK vs planning | `ch03_ik_vs_planning.py` | `select_ik_solution`: pick the closest valid, collision-free IK branch |
| 04 Collision checking | `ch04_collision_checking.py` | `capsule_sphere_clearance`: the gap between a link capsule and a sphere |
| 05 Sampling-based planning | `ch05_sampling_based_planning.py` | `nearest` and `steer`, the two halves of every RRT step |
| 06 Path smoothing | `ch06_path_smoothing.py` | `shortcut`: greedy shortcutting of a zig-zag path |
| 07 Path vs trajectory | `ch07_path_vs_trajectory.py` | `rest_to_rest_duration`: the bang-coast-bang time TOPP-RA computes |
| 08 TOPP-RA | `ch08_toppra.py` | `slowest_speed_on_circle`: how curvature caps speed (checked against TOPP-RA) |
| 09 Ruckig vs TOPP-RA | `ch09_ruckig_vs_toppra.py` | `jerk_limited_ramp_time`: what a jerk limit costs (checked against Ruckig) |
| 10 Controllers and execution | `ch10_controllers_and_execution.py` | `control_torque` (PD + feedforward) and `delay_error` (what command latency costs) |

## How it works

1. Open the file and replace `raise NotImplementedError(...)` with your code. The docstring has hints.
2. From the repo root, run:

   ```bash
   python -m exercises check 05     # one chapter (or: pytest exercises/checks/test_ch05.py)
   python -m exercises check all    # everything
   ```

3. A failing check prints what went wrong and a hint. Untouched exercises show as *waiting*, not as errors.

Reference solutions are in [`solutions/`](solutions). Try first: a failing check teaches more than a finished answer.

## Challenges: beat par

`my_challenges.py` holds two entries. They work, but they're naive. Improve them and run:

```bash
python -m exercises challenge
```

```text
challenge            score (lower wins)          you        par
----------------------------------------------------------------
fewest-checks        collision checks           7692        297
shortest-path        path length [rad]         12.09       8.06
fastest-trajectory   duration [s]               6.00       2.32
```

- **fewest-checks / shortest-path:** plan the UR5 around demo 00's three obstacles. Every `state_space.is_valid()`
  call is counted. Every edge you return is re-verified every 0.02 rad, so a path that clips an obstacle is
  disqualified. Fewer checks and a shorter path pull against each other. Can you win both?
- **fastest-trajectory:** time a fixed 12-waypoint path within velocity and acceleration limits, staying within
  0.01 rad of it. The starter stops at every waypoint. Can you get under par?

Your exact numbers can differ by a check or two between platforms; par is always recomputed on your machine.

"Par" is the repo's own reference entry (`solutions/my_challenges.py`). The rules live in
[`challenges.py`](challenges.py).
