"""Chapter 11: straight tool lines by IK (core.cartesian) and OMPL's constrained planning (planners.constrained)."""

import numpy as np
import pytest

from core.cartesian import cartesian_line, tilt_deg, upright, upright_at_height
from core.collision_manager import Box, ShapeCollisionManager
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace

SEED = np.array([0.0, -1.2, 1.4, -1.77, -1.57, 0.0])
LINE_A = ([0.45, 0.20, 0.25], [0.45, -0.20, 0.25])


@pytest.fixture(scope="module")
def robot():
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, [Box([0.45, -0.35, 0.05], [0.10, 0.10, 0.10])]))
    return robot


# URKinematics.inverse_kinematics keeps a solution only if FK reproduces the target pose to within 1e-9 in every
# entry (core/kinematics/ur_kinematics.py). That is the precision the IK promises.
IK_TOL = 1e-9


def test_a_reachable_line_is_solved_completely_on_one_branch(robot):
    result = cartesian_line(robot, *LINE_A, SEED)
    assert result.reason == result.status == "ok" and result.fraction == 1.0
    assert len(result.path) == 81                            # 40 cm in 5 mm steps, both ends included
    assert result.max_joint_step < 0.02                      # no flips: every step is small
    start, end = (np.asarray(p) for p in LINE_A)
    for i, q in enumerate(result.path):
        np.testing.assert_allclose(robot.fk(q)[:3, 3], start + (end - start) * i / 80, atol=IK_TOL)
        # Upright to the IK's precision: the target's tool z-axis points straight down, so its horizontal part is
        # at most sqrt(2) x IK_TOL (a tilt below 1e-7 deg). Checked on that part, not with tilt_deg: arccos near 0
        # turns one rounding step in the z-axis's vertical part into 8.5e-7 deg, so tilt_deg can't resolve tilts
        # below about 1e-6 deg, and its last bits differ by platform (1.2e-6 deg with numpy 1.26 on Linux x86).
        assert np.linalg.norm(robot.fk(q)[:2, 2]) <= np.sqrt(2) * IK_TOL


def test_a_joint_passing_pi_is_followed_not_flipped(robot):
    # IK returns angles in (-pi, pi]; the UR5's joints turn +-2pi. On line B, joint 5 passes pi: without unwrapping
    # the nearest returned branch is a different one, and the line used to stop at 54 % with a fake "flip".
    result = cartesian_line(robot, [0.30, 0.25, 0.25], [-0.30, 0.25, 0.25], SEED)
    assert result.reason == "ok" and result.max_joint_step < 0.05
    assert result.path[:, 4].min() < -np.pi < result.path[:, 4].max()


def test_the_base_joint_can_cross_pi(robot):
    def around(angle, radius=0.45, height=0.25):
        return [radius * np.cos(angle), radius * np.sin(angle), height]
    result = cartesian_line(robot, around(3.2), around(3.5), [3.0, -1.2, 1.4, -1.77, -1.57, 0.0])
    assert result.reason == "ok" and result.max_joint_step < 0.05
    assert result.path[:, 0].min() < np.pi < result.path[:, 0].max()


def test_joints_racing_near_the_edge_of_reach_stop_the_line(robot):
    # Straight out to x = 0.95 m: the elbow straightens (a singularity) and the joints speed up before IK runs out.
    result = cartesian_line(robot, [0.45, 0.10, 0.25], [0.95, 0.10, 0.25], SEED)
    assert result.reason == "joint jump" and "joint 3" in result.status
    assert 0.7 < result.fraction < 0.85                       # like MoveIt's computeCartesianPath return value
    assert result.max_joint_step < 0.05


def test_a_line_through_an_obstacle_stops_before_it(robot):
    result = cartesian_line(robot, [0.45, -0.05, 0.12], [0.45, -0.50, 0.12], SEED)
    assert result.reason == "collision" and result.status == "collision at step 42" and len(result.path) == 42
    assert not any(robot.in_collision(q) for q in result.path)


def test_a_line_starting_out_of_reach_stops_with_no_ik(robot):
    # The UR5 reaches about 0.85 m. (A line that only ENDS out of reach stops earlier with a "joint jump": see above.)
    result = cartesian_line(robot, [1.50, 0.0, 0.25], [0.45, 0.0, 0.25], SEED)
    assert result.reason == "no IK" and result.fraction == 0.0 and len(result.path) == 0


def test_constraint_functions_vanish_on_a_level_upright_line(robot):
    for q in cartesian_line(robot, *LINE_A, SEED).path:
        assert np.abs(upright(robot)(q)).max() < 1e-12
        assert np.abs(upright_at_height(robot, 0.25)(q)).max() < 1e-12
    assert np.abs(upright_at_height(robot, 0.30)(SEED)).max() > 1e-3


def test_the_atlas_planner_keeps_the_cup_upright_around_a_wall():
    pytest.importorskip("ompl")
    from core.cartesian import tool_pose
    from core.kinematics.ur_kinematics import URKinematics
    from planners.constrained import plan_constrained

    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, [Box([0.45, 0.0, 0.25], [0.30, 0.04, 0.50])]))
    space = JointStateSpace(robot)
    lower, upper = robot.joint_limits()

    def ik(position):
        solutions = [q for q in URKinematics(robot.kinematics).inverse_kinematics(tool_pose(position))
                     if np.all(q >= lower) and np.all(q <= upper)]
        return min(solutions, key=lambda q: np.linalg.norm(q - SEED))

    q_start, q_goal = ik([0.45, 0.30, 0.30]), ik([0.45, -0.30, 0.30])

    def plan(**kwargs):
        # The planner is random: here it returns None about once in 60 runs, in seconds, not at the timeout. So give
        # it three tries, and the test fails only if the planner really can't do this.
        for _ in range(3):
            path, _ = plan_constrained(space, upright(robot), 2, q_start, q_goal, timeout=30.0, **kwargs)
            if path is not None:
                return path

    # Every returned edge is re-checked every `edge_step` rad, and only that is promised: at the course's 0.05 rad, about
    # one path in 30 grazes the wall (0.55 mm deep) between two checked states, which a finer check finds. So ask for
    # the resolution this test checks at; the planner's re-check, not luck, then keeps every edge clear.
    edge_step = 0.005
    path = plan(edge_step=edge_step)
    assert path is not None
    np.testing.assert_allclose(path[0], q_start, atol=1e-6)
    np.testing.assert_allclose(path[-1], q_goal, atol=1e-6)
    assert all(space.is_valid(q) for q in path)
    assert max(tilt_deg(robot, q) for q in path) < 0.05      # within the 1e-4 constraint tolerance
    for a, b in zip(path, path[1:]):
        steps = max(1, int(np.ceil(np.linalg.norm(b - a) / edge_step)))
        assert all(space.is_valid(a + (b - a) * k / steps) for k in range(steps + 1))

    # A validity callable can add a rule the state space doesn't know: here, keep the tool above 20 cm.
    def high_enough(q):
        return space.is_valid(q) and robot.fk(q)[2, 3] >= 0.20
    path = plan(is_valid=high_enough)
    assert path is not None and all(robot.fk(q)[2, 3] >= 0.20 for q in path)


def test_plan_constrained_rejects_an_unknown_method():
    pytest.importorskip("ompl")
    from planners.constrained import plan_constrained

    with pytest.raises(ValueError, match="atlas"):
        plan_constrained(None, None, 2, None, None, method="lattice")


def test_plan_constrained_refuses_an_end_off_the_constraint_at_once():
    """#97: a start that tilts the cup used to make OMPL search for the whole timeout and return None."""
    pytest.importorskip("ompl")
    import time

    from core.cartesian import tool_pose
    from core.kinematics.ur_kinematics import URKinematics
    from planners.constrained import plan_constrained

    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, [Box([0.45, 0.0, 0.25], [0.30, 0.04, 0.50])]))
    space = JointStateSpace(robot)
    lower, upper = robot.joint_limits()
    q_start, q_goal = (min((q for q in URKinematics(robot.kinematics).inverse_kinematics(tool_pose(p))
                            if np.all(q >= lower) and np.all(q <= upper)), key=lambda q: np.linalg.norm(q - SEED))
                       for p in ([0.45, 0.30, 0.30], [0.45, -0.30, 0.30]))
    tilted = q_start.copy()
    tilted[3] += 0.15                                          # wrist 1: the cup leans about 8.6 degrees
    t0 = time.perf_counter()
    with pytest.raises(ValueError, match="q_start is .* off the constraint"):
        plan_constrained(space, upright(robot), 2, tilted, q_goal, timeout=30.0)
    with pytest.raises(ValueError, match="q_goal is .* off the constraint"):
        plan_constrained(space, upright(robot), 2, q_start, tilted, timeout=30.0)
    with pytest.raises(ValueError, match="q_goal is not valid"):
        plan_constrained(space, upright(robot), 2, q_start, q_goal, timeout=30.0,
                         is_valid=lambda q: not np.array_equal(q, q_goal))
    assert time.perf_counter() - t0 < 5.0


def test_plan_constrained_measures_an_end_like_ompl():
    """An end 0.9 x tolerance off in each of 3 equations is off by 1.56 x tolerance in OMPL's measure (the error's
    length), so OMPL would never accept it: plan_constrained must refuse it at once, not search until the timeout."""
    pytest.importorskip("ompl")
    from planners.constrained import plan_constrained

    space = JointStateSpace(UR5RobotModel())
    with pytest.raises(ValueError, match="q_start is 1.56e-04 off the constraint"):
        plan_constrained(space, lambda q: np.full(3, 0.9e-4), 3, SEED, SEED, tolerance=1e-4, timeout=2.0)
