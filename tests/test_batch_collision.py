"""Batch collision checking (chapter 15): every batch answer must equal the one-configuration answer.

``in_collision_batch`` is only worth having if it never disagrees with ``in_collision``, which stays the reference.
"""

import importlib

import numpy as np
import pytest

from core.collision_manager import (
    Box,
    Cylinder,
    ShapeCollisionManager,
    Sphere,
    segment_segment_distance,
    segment_segment_distance_batch,
)
from core.robot_model import ROBOTS, robot_model
from core.state_space import JointStateSpace

demo00 = importlib.import_module("demos.00_start_here")


def _random_configs(robot, n, seed=0):
    lo, hi = robot.joint_limits()
    return np.random.default_rng(seed).uniform(lo, hi, (n, robot.dof()))


@pytest.fixture(scope="module")
def demo_robot():
    robot = robot_model("ur5")
    demo00.SCENE.apply_collision(robot)
    return robot


def test_segment_distance_batch_matches_scalar_including_degenerate_pairs():
    rng = np.random.default_rng(1)
    p1, q1, p2, q2 = (rng.normal(size=(500, 3)) for _ in range(4))
    q1[:50] = p1[:50]                                   # first segment is a point
    q2[50:100] = p2[50:100]                             # second is a point
    q1[100:120], q2[100:120] = p1[100:120], p2[100:120]  # both are points
    q2[120:170] = p2[120:170] + 2.0 * (q1[120:170] - p1[120:170])   # parallel
    expected = [segment_segment_distance(*map(list, s)) for s in zip(p1, q1, p2, q2)]
    np.testing.assert_allclose(segment_segment_distance_batch(p1, q1, p2, q2), expected, atol=1e-9)


@pytest.mark.parametrize("name", list(ROBOTS))
def test_capsule_segments_batch_matches_the_loop(name):
    robot = robot_model(name)
    Q = _random_configs(robot, 50)
    starts, ends = robot.capsule_segments_batch(Q)
    for q, s, e in zip(Q, starts, ends):
        s0, e0 = robot.capsule_segments(q)
        np.testing.assert_allclose(s, s0, atol=1e-12)
        np.testing.assert_allclose(e, e0, atol=1e-12)


def test_capsule_segments_batch_loops_for_another_chain():
    robot = robot_model("so101")
    Q = _random_configs(robot, 5)
    starts, ends = robot.capsule_segments_batch(Q)
    for q, s, e in zip(Q, starts, ends):
        s0, e0 = robot.capsule_segments(q)
        np.testing.assert_allclose(s, s0)
        np.testing.assert_allclose(e, e0)


def test_capsule_segments_batch_rejects_a_wrong_shape():
    with pytest.raises(ValueError, match="finite"):
        robot_model("ur5").capsule_segments_batch(np.zeros(6))


def test_batch_matches_scalar_on_random_configurations(demo_robot):
    Q = _random_configs(demo_robot, 2000)
    expected = np.array([demo_robot.in_collision(q) for q in Q])
    np.testing.assert_array_equal(demo_robot._collision_manager.in_collision_batch(Q), expected)
    assert 0.2 < expected.mean() < 0.95, "the sample must contain both free and colliding configurations"


def test_batch_matches_scalar_along_the_demo_line(demo_robot):
    alphas = np.linspace(0.0, 1.0, 200)[:, None]
    Q = demo00.Q_START + alphas * (demo00.Q_GOAL - demo00.Q_START)
    expected = np.array([demo_robot.in_collision(q) for q in Q])
    np.testing.assert_array_equal(demo_robot._collision_manager.in_collision_batch(Q), expected)
    assert expected.any() and not expected.all()


@pytest.mark.parametrize("floor_z", [0.0, None])
def test_batch_matches_scalar_with_every_shape_type(floor_z):
    robot = robot_model("ur5")
    shapes = [Box(np.array([0.3, 0.2, 0.4]), np.array([0.2, 0.1, 0.3])),
              Sphere(np.array([-0.3, 0.3, 0.3]), 0.12),
              Cylinder(np.array([0.1, -0.4, 0.3]), 0.08, 0.6)]
    manager = ShapeCollisionManager(robot, shapes, floor_z=floor_z)
    Q = _random_configs(robot, 1500, seed=3)
    expected = np.array([manager.in_collision(q) for q in Q])
    np.testing.assert_array_equal(manager.in_collision_batch(Q), expected)
    assert expected.any() and not expected.all()


def test_batch_without_self_collision_matches_scalar():
    robot = robot_model("ur5")
    manager = ShapeCollisionManager(robot, [Sphere(np.array([0.3, 0.3, 0.4]), 0.1)], self_collision=False)
    Q = _random_configs(robot, 500, seed=4)
    np.testing.assert_array_equal(manager.in_collision_batch(Q), [manager.in_collision(q) for q in Q])


def test_batch_of_other_sizes_and_for_another_chain():
    robot = robot_model("so101")
    manager = ShapeCollisionManager(robot, [Sphere(np.array([0.15, 0.0, 0.15]), 0.06)])
    Q = _random_configs(robot, 200, seed=5)
    np.testing.assert_array_equal(manager.in_collision_batch(Q), [manager.in_collision(q) for q in Q])
    assert manager.in_collision_batch(Q[:1]).shape == (1,)
    assert manager.in_collision_batch(Q[:0]).shape == (0,)


def test_batch_leaves_the_log_and_counter_alone(demo_robot):
    from core import collision_manager
    manager = demo_robot._collision_manager
    manager.clear_log()
    before = collision_manager.CHECKS[0]
    manager.in_collision_batch(_random_configs(demo_robot, 100))
    assert collision_manager.CHECKS[0] == before and manager.get_collision_log() == []


def test_is_valid_batch_matches_is_valid_including_joint_limits(demo_robot):
    space = JointStateSpace(demo_robot)
    Q = _random_configs(demo_robot, 500, seed=6)
    Q[:40, 0] = space.upper[0] + 0.1                    # outside the limits
    expected = np.array([space.is_valid(q) for q in Q])
    np.testing.assert_array_equal(space.is_valid_batch(Q), expected)
    assert not space.is_valid_batch(Q[:40]).any()


def test_is_valid_batch_without_a_batch_manager_loops():
    robot = robot_model("ur5")                          # no collision manager: nothing collides
    space = JointStateSpace(robot)
    Q = _random_configs(robot, 20, seed=7)
    np.testing.assert_array_equal(space.is_valid_batch(Q), [space.is_valid(q) for q in Q])
