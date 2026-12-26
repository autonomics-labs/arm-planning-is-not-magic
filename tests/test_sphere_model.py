"""The sphere model (chapter 15): k spheres per capsule are inside the capsule, so they can only miss, never invent, hits."""

import importlib

import numpy as np
import pytest

from core.collision_manager import Box, Cylinder, ShapeCollisionManager, Sphere
from core.robot_model import robot_model
from core.sphere_model import sphere_centres, sphere_in_collision_batch

demo00 = importlib.import_module("demos.00_start_here")


@pytest.fixture(scope="module")
def setup():
    robot = robot_model("ur5")
    manager = demo00.SCENE.apply_collision(robot)
    lo, hi = robot.joint_limits()
    Q = np.random.default_rng(0).uniform(lo, hi, (3000, 6))
    return manager, Q, manager.in_collision_batch(Q)


def test_centres_are_the_midpoints_of_equal_slices():
    centres = sphere_centres(np.zeros((2, 3)), np.array([[4.0, 0, 0], [0, 0, 8.0]]), 4)
    assert centres.shape == (2, 4, 3)
    np.testing.assert_allclose(centres[0, :, 0], [0.5, 1.5, 2.5, 3.5])
    np.testing.assert_allclose(centres[1, :, 2], [1.0, 3.0, 5.0, 7.0])


def test_centres_need_at_least_one_sphere():
    with pytest.raises(ValueError, match="at least one"):
        sphere_centres(np.zeros(3), np.ones(3), 0)


@pytest.mark.parametrize("k", [1, 2, 4, 8])
def test_spheres_never_report_a_hit_the_capsules_do_not(setup, k):
    manager, Q, capsule = setup
    spheres = sphere_in_collision_batch(manager, Q, k)
    assert not (spheres & ~capsule).any(), "a sphere lies inside its capsule, so it cannot hit what the capsule misses"


def test_one_thin_sphere_misses_hits_that_more_spheres_find(setup):
    manager, Q, capsule = setup
    Q, capsule = Q[:600], capsule[:600]                                     # k=16 builds (B, pairs, 16, 16) arrays
    missed = [int((capsule & ~sphere_in_collision_batch(manager, Q, k)).sum()) for k in (1, 4, 16)]
    assert missed[0] > 0, "k=1 must miss some collisions, or the model is not thinner than the capsules"
    assert missed[0] > missed[1] >= missed[2]
    assert missed[2] < 0.01 * capsule.sum(), "many spheres should fill the gaps"


def test_a_sphere_obstacle_in_the_gap_between_spheres_is_missed_then_found():
    robot = robot_model("ur5")
    q = demo00.Q_START
    starts, ends = robot.capsule_segments(q)
    k = int(np.argmax(np.linalg.norm(ends - starts, axis=1)))               # the longest capsule
    middle = (starts[k] + ends[k]) / 2
    # k=2 has its centres at 1/4 and 3/4 of the axis; put a small obstacle at the middle, a quarter-length from both.
    manager = ShapeCollisionManager(robot, [Sphere(middle, 0.001)], self_collision=False, floor_z=None)
    radii = manager._radii
    assert manager.in_collision_batch(q[None])[0], "the obstacle touches the capsule's axis"
    assert np.linalg.norm(ends[k] - starts[k]) / 4 > radii[k], "the test needs a gap wider than the radius"
    assert not sphere_in_collision_batch(manager, q[None], 2)[0]
    assert sphere_in_collision_batch(manager, q[None], 3)[0], "an odd k puts a sphere on the middle"


def test_every_shape_type_and_the_floor_are_covered_and_never_exceed_the_capsule_model():
    robot = robot_model("ur5")
    shapes = [Box(np.array([0.3, 0.2, 0.4]), np.array([0.2, 0.1, 0.3])),
              Sphere(np.array([-0.3, 0.3, 0.3]), 0.12),
              Cylinder(np.array([0.1, -0.4, 0.3]), 0.08, 0.6)]
    manager = ShapeCollisionManager(robot, shapes)
    lo, hi = robot.joint_limits()
    Q = np.random.default_rng(2).uniform(lo, hi, (1500, 6))
    capsule = manager.in_collision_batch(Q)
    spheres = sphere_in_collision_batch(manager, Q, 4)
    assert not (spheres & ~capsule).any()
    assert spheres.sum() > 0.5 * capsule.sum(), "most collisions are still found with 4 spheres"


def test_without_floor_and_self_collision_the_model_has_less_to_hit():
    robot = robot_model("ur5")
    manager = ShapeCollisionManager(robot, [], self_collision=False, floor_z=None)
    Q = np.random.default_rng(3).uniform(*robot.joint_limits(), (200, 6))
    assert not sphere_in_collision_batch(manager, Q, 3).any()
