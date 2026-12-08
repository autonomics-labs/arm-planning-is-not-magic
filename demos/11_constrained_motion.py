#!/usr/bin/env python3
"""
Demo 11 (optional chapter): constrained and Cartesian motion on the UR5.

1. Straight tool lines by IK at every 5 mm (core.cartesian.cartesian_line): one works, one flips a branch, one collides.
2. "Keep the cup upright": how rare upright samples are, how far a plain RRT-Connect path tips the cup, and OMPL's
   atlas planner, which keeps it upright (needs OMPL).
3. "Carry the tray level at a fixed height": the atlas plan, then what chapter 06's shortcut does to it.

Try: python demos/11_constrained_motion.py --projection   (also OMPL's projection space: slow, about a minute)
"""

import argparse

import numpy as np

from core.cartesian import cartesian_line, tilt_deg, tool_pose, upright, upright_at_height
from core.collision_manager import Box, ShapeCollisionManager
from core.kinematics.ur_kinematics import URKinematics
from core.path_smoothing import shortcut_smoothing
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import OMPL_AVAILABLE, ScratchPlanner

SEED_Q = np.array([0.0, -1.2, 1.4, -1.77, -1.57, 0.0])       # elbow up, wrist down: the branch every line starts on
LINES = {
    "A: 40 cm sideways in front of the robot": ([0.45, 0.20, 0.25], [0.45, -0.20, 0.25]),
    "B: the same height, crossing behind the base axis": ([0.30, 0.25, 0.25], [-0.30, 0.25, 0.25]),
    "C: low, through a box on the table": ([0.45, -0.05, 0.12], [0.45, -0.50, 0.12]),
    "D: 50 cm straight out, toward the edge of reach": ([0.45, 0.10, 0.25], [0.95, 0.10, 0.25]),
}
TABLE_BOX = Box(np.array([0.45, -0.35, 0.05]), np.array([0.10, 0.10, 0.10]))
WALL = Box(np.array([0.45, 0.0, 0.25]), np.array([0.30, 0.04, 0.50]))   # between the cup's start and goal
HEIGHT = 0.30


def robot_with(*shapes):
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, list(shapes)))
    return robot


def ik_near(robot, position, seed=SEED_Q):
    """The IK solution for an upright tool at ``position`` nearest ``seed``, within the joint limits."""
    lower, upper = robot.joint_limits()
    solutions = [q for q in URKinematics(robot.kinematics).inverse_kinematics(tool_pose(position))
                 if np.all(q >= lower) and np.all(q <= upper)]
    return min(solutions, key=lambda q: np.linalg.norm(q - seed))


def dense(path, per_segment=10):
    """The path as a controller executes it: straight joint-space segments between the states."""
    return [a + (b - a) * k / per_segment for a, b in zip(path, path[1:]) for k in range(per_segment)] + [path[-1]]


def straight_lines():
    print("1. Straight tool lines (exact IK every 5 mm, staying on one branch)")
    robot = robot_with(TABLE_BOX)
    for name, (start, end) in LINES.items():
        result = cartesian_line(robot, start, end, SEED_Q)
        print(f"   {name}: {result.fraction:.0%} of the line, {result.status}; "
              f"largest joint step {result.max_joint_step:.3f} rad")


def keep_the_cup_upright(projection):
    print("\n2. Keep the cup upright (tool z vertical), with a wall between start and goal")
    robot = robot_with(WALL)
    space = JointStateSpace(robot)
    q_start, q_goal = ik_near(robot, [0.45, 0.30, HEIGHT]), ik_near(robot, [0.45, -0.30, HEIGHT])
    rng = np.random.default_rng(0)
    samples = 20_000
    near = sum(tilt_deg(robot, space.sample_uniform(rng)) < 5.0 for _ in range(samples))
    print(f"   rejection sampling: {near / samples:.2%} of {samples:,} uniform samples are within 5 deg of upright, "
          "and none is exactly upright")
    plain = ScratchPlanner(space, "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=10.0)
    print(f"   plain RRT-Connect: {len(plain)} states; the cup tips up to "
          f"{max(tilt_deg(robot, q) for q in dense(plain)):.0f} deg on the way")
    if not OMPL_AVAILABLE:
        print("   (OMPL is not installed: pip install ompl, to plan on the constraint itself)")
        return
    from planners.constrained import plan_constrained
    runs = [("atlas", 0.05)] + ([("projection", 0.2), ("projection", 0.05)] if projection else [])
    for i, (method, delta) in enumerate(runs):
        path, seconds = plan_constrained(space, upright(robot), 2, q_start, q_goal, method=method, delta=delta,
                                         seed=1 if i == 0 else None, timeout=30.0)   # OMPL seeds once per process
        if path is None:
            print(f"   OMPL {method}, delta {delta}: no path in {seconds:.0f} s")
        else:
            print(f"   OMPL {method}, delta {delta}: {len(path)} states in {seconds:.1f} s; the cup tilts at most "
                  f"{max(tilt_deg(robot, q) for q in dense(path)):.3f} deg")


def carry_the_tray():
    print("\n3. Carry the tray level at a fixed height (upright, and the tool at 30 cm)")
    if not OMPL_AVAILABLE:
        print("   (needs OMPL: pip install ompl)")
        return
    from planners.constrained import plan_constrained
    robot = robot_with(WALL)
    space = JointStateSpace(robot)
    q_start, q_goal = ik_near(robot, [0.45, 0.30, HEIGHT]), ik_near(robot, [0.45, -0.30, HEIGHT])
    path, seconds = plan_constrained(space, upright_at_height(robot, HEIGHT), 3, q_start, q_goal, timeout=60.0)
    if path is None:
        print(f"   OMPL atlas: no path in {seconds:.0f} s")
        return

    def height_error(p):
        return max(abs(robot.fk(q)[2, 3] - HEIGHT) for q in dense(p)) * 1000

    print(f"   OMPL atlas: {len(path)} states in {seconds:.1f} s; height error at most {height_error(path):.2f} mm")
    short = shortcut_smoothing(list(path), collision_check=lambda q: not space.is_valid(q), max_iterations=200,
                               rng=np.random.RandomState(1))  # shortcutting picks random pairs of states
    print(f"   after chapter 06's shortcut: {len(short)} states, height error {height_error(short):.0f} mm. "
          "The shortcut checks collisions, not the constraint (exercise 11 fixes it).")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    parser.add_argument("--headless", action="store_true", help="accepted for CI; this demo never opens a window")
    parser.add_argument("--projection", action="store_true", help="also run OMPL's projection space (slow)")
    args = parser.parse_args()
    straight_lines()
    keep_the_cup_upright(args.projection)
    carry_the_tray()


if __name__ == "__main__":
    main()
