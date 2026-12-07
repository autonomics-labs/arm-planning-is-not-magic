"""
Tests for collision shapes and managers (core/collision_manager.py).

Collision checking in this repo is separated from planning:
  - CollisionShape (Box, Sphere, Cylinder) — geometric primitives
  - CollisionManager — delegates collision queries to shapes
  - NullCollisionManager — always returns False (open world)
  - ShapeCollisionManager — checks ALL link positions against all shapes

The key architectural insight: ShapeCollisionManager checks every link frame
(not just the EE), so the robot body is fully accounted for.
"""

import numpy as np
import pytest

from core.collision_manager import (
    Box,
    Cylinder,
    NullCollisionManager,
    ShapeCollisionManager,
    Sphere,
)
from core.robot_model import UR5RobotModel

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture
def robot():
    """UR5 without a collision manager (FK only, no collision)."""
    return UR5RobotModel(use_opw=True, collision_manager=None)


# ---------------------------------------------------------------------------
# Box
# ---------------------------------------------------------------------------

def test_box_contains_center():
    """A point at the center of a box must be inside it.

    The center is the most obviously interior point.
    """
    box = Box(center=np.array([1.0, 2.0, 3.0]), size=np.array([1.0, 1.0, 1.0]))
    assert box.check_point(np.array([1.0, 2.0, 3.0]))


def test_box_excludes_far_point():
    """A point 10 m away from the box center must not be inside it."""
    box = Box(center=np.array([0.0, 0.0, 0.0]), size=np.array([1.0, 1.0, 1.0]))
    assert not box.check_point(np.array([10.0, 0.0, 0.0]))


# ---------------------------------------------------------------------------
# Sphere
# ---------------------------------------------------------------------------

def test_sphere_contains_center():
    """A point at the sphere center must be inside (distance = 0 <= radius)."""
    sphere = Sphere(center=np.array([0.0, 0.0, 0.5]), radius=0.3)
    assert sphere.check_point(np.array([0.0, 0.0, 0.5]))


def test_sphere_boundary():
    """A point exactly at the radius boundary is inside; just outside is not.

    The check uses <=, so the surface itself counts as interior (solid sphere).
    """
    center = np.array([0.0, 0.0, 0.0])
    radius = 0.5
    sphere = Sphere(center=center, radius=radius)

    # Exactly at the boundary: distance == radius, so check_point returns True
    on_boundary = np.array([radius, 0.0, 0.0])
    assert sphere.check_point(on_boundary), "Surface point should be inside"

    # Just outside: distance slightly > radius
    just_outside = np.array([radius + 1e-4, 0.0, 0.0])
    assert not sphere.check_point(just_outside), "Point just outside should not be inside"


# ---------------------------------------------------------------------------
# Cylinder
# ---------------------------------------------------------------------------

def test_cylinder_contains_center():
    """A point at the cylinder center must be inside it."""
    cyl = Cylinder(center=np.array([0.0, 0.0, 0.0]), radius=0.3, height=1.0)
    assert cyl.check_point(np.array([0.0, 0.0, 0.0]))


def test_cylinder_excludes_outside_radius():
    """A point beyond the cylinder's radial boundary must not be inside."""
    cyl = Cylinder(center=np.array([0.0, 0.0, 0.0]), radius=0.3, height=1.0)
    # At the right Z but too far in X
    assert not cyl.check_point(np.array([1.0, 0.0, 0.0]))


def test_cylinder_excludes_outside_height():
    """A point above z_max must not be inside the cylinder.

    The cylinder is axis-aligned along Z, so height bounds are the z_min/z_max
    of the cylinder centered at `center`.
    """
    cyl = Cylinder(center=np.array([0.0, 0.0, 0.0]), radius=0.3, height=1.0)
    # z_max = 0.0 + 0.5 = 0.5, so z=1.0 is outside
    assert not cyl.check_point(np.array([0.0, 0.0, 1.0]))


# ---------------------------------------------------------------------------
# NullCollisionManager
# ---------------------------------------------------------------------------

def test_null_collision_manager_always_false(robot):
    """NullCollisionManager must always report no collision.

    This manager is used when there are no obstacles in the scene.
    Any configuration — including extreme ones — must return False.
    """
    null_cm = NullCollisionManager()
    q_zero = np.zeros(6)
    q_extreme = np.array([2.9, -1.5, 2.5, -3.0, 2.5, 3.0])
    assert not null_cm.in_collision(q_zero)
    assert not null_cm.in_collision(q_extreme)


# ---------------------------------------------------------------------------
# ShapeCollisionManager
# ---------------------------------------------------------------------------

def test_shape_collision_manager_no_shapes(robot):
    """A ShapeCollisionManager with no shapes must report no collision.

    With an empty scene, every configuration is collision-free — same as Null.
    """
    cm = ShapeCollisionManager(robot_model=robot)
    assert not cm.in_collision(np.zeros(6))


def test_shape_collision_manager_detects_link_collision(robot):
    """Placing a sphere at the UR5 EE position must trigger a collision.

    Strategy:
      1. Use FK to find where the EE is for q_test.
      2. Place a sphere centered exactly there.
      3. The ShapeCollisionManager checks ALL link positions, so when the EE
         link position falls inside the sphere, in_collision returns True.
    """
    q_test = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])
    T = robot.fk(q_test)
    ee_pos = T[:3, 3]

    # Sphere centered at EE with generous radius to avoid float edge cases
    sphere = Sphere(center=ee_pos, radius=0.05)
    cm = ShapeCollisionManager(robot_model=robot, shapes=[sphere])
    robot.set_collision_manager(cm)

    assert cm.in_collision(q_test), \
        "Expected collision when sphere is placed at EE link position"


def test_collision_log_populated(robot):
    """After a collision is detected, the collision log must be non-empty.

    The log stores metadata about each collision event (config, link, shape type),
    which is useful for debugging why a path was rejected.
    """
    q_test = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])
    T = robot.fk(q_test)
    ee_pos = T[:3, 3]

    sphere = Sphere(center=ee_pos, radius=0.05)
    cm = ShapeCollisionManager(robot_model=robot, shapes=[sphere])

    cm.in_collision(q_test)  # trigger the collision

    log = cm.get_collision_log()
    assert len(log) > 0, "Collision log should be populated after a collision"


def test_collision_log_cleared(robot):
    """After clear_log(), the collision log must be empty.

    Logs should be clearable between planning attempts so they don't
    accumulate across unrelated queries.
    """
    q_test = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])
    T = robot.fk(q_test)
    ee_pos = T[:3, 3]

    sphere = Sphere(center=ee_pos, radius=0.05)
    cm = ShapeCollisionManager(robot_model=robot, shapes=[sphere])

    cm.in_collision(q_test)  # populate the log
    cm.clear_log()

    assert cm.get_collision_log() == [], "Log should be empty after clear_log()"


# ---------------------------------------------------------------------------
# Exact analytic capsule collision tests (Issue #12)
# ---------------------------------------------------------------------------

def test_box_and_cylinder_capsule_no_false_negative_between_samples():
    """Obstacles strictly inside a capsule between 11-sample points must be detected."""
    # Exact reproduction from #12: 0.4 m segment along X with 35 mm radius;
    # obstacle at x=0.02 (halfway between sample 0 at x=0.0 and sample 1 at x=0.04)
    # and y=0.034 (< 0.035 capsule radius) is strictly inside the capsule.
    center = np.array([0.02, 0.034, 0.0])
    box = Box(center, np.full(3, 0.002))
    cyl = Cylinder(center, radius=0.001, height=0.002)
    p1 = np.zeros(3)
    p2 = np.array([0.4, 0.0, 0.0])

    assert box.check_capsule(p1, p2, 0.035), "Box between sample points must collide"
    assert cyl.check_capsule(p1, p2, 0.035), "Cylinder between sample points must collide"


def test_box_capsule_thin_slab_crossing():
    """A thin box crossing a long segment between sample points must be detected."""
    # Segment runs x in [0, 1]; thin box at x in [0.245, 0.255] lies between
    # 11-point samples at x=0.2 and x=0.3.
    thin_box = Box(center=np.array([0.25, 0.0, 0.0]), size=np.array([0.01, 0.2, 0.2]))
    assert thin_box.check_capsule(np.zeros(3), np.array([1.0, 0.0, 0.0]), 0.01)


def test_capsule_zero_length_and_tangency():
    """Zero-length capsules and tangency boundaries must be handled accurately."""
    p = np.array([0.0, 0.0, 0.0])

    # Box spanning [0.1, 0.3] in X, [-0.1, 0.1] in Y/Z
    box = Box(center=np.array([0.2, 0.0, 0.0]), size=np.array([0.2, 0.2, 0.2]))
    assert box.check_capsule(p, p, 0.1 + 1e-9)
    assert not box.check_capsule(p, p, 0.1 - 1e-5)
    # Box corner tangency: closest point on box is (0.1, 0.1, 0.1), dist = sqrt(0.03)
    p_corner = np.array([0.0, 0.2, 0.2])
    d_corner = float(np.sqrt(0.1**2 + 0.1**2 + 0.1**2))
    assert box.check_capsule(p_corner, p_corner, d_corner + 1e-9)
    assert not box.check_capsule(p_corner, p_corner, d_corner - 1e-5)

    # Cylinder at origin, radius=0.1, height=0.2 (z in [-0.1, 0.1])
    cyl = Cylinder(center=np.array([0.0, 0.0, 0.0]), radius=0.1, height=0.2)
    assert cyl.check_capsule(np.array([0.2, 0.0, 0.0]), np.array([0.2, 0.0, 0.0]), 0.1 + 1e-9)
    assert not cyl.check_capsule(np.array([0.2, 0.0, 0.0]), np.array([0.2, 0.0, 0.0]), 0.1 - 1e-5)
    # Top disk tangency
    assert cyl.check_capsule(np.array([0.0, 0.0, 0.2]), np.array([0.0, 0.0, 0.2]), 0.1 + 1e-9)
    assert not cyl.check_capsule(np.array([0.0, 0.0, 0.2]), np.array([0.0, 0.0, 0.2]), 0.1 - 1e-5)
    # Outer rim corner: r=0.2 (dr=0.1), z=0.2 (dz=0.1) -> dist = sqrt(0.02)
    p_rim = np.array([0.2, 0.0, 0.2])
    d_rim = float(np.sqrt(0.1**2 + 0.1**2))
    assert cyl.check_capsule(p_rim, p_rim, d_rim + 1e-9)
    assert not cyl.check_capsule(p_rim, p_rim, d_rim - 1e-5)

    # Sphere at origin, radius=0.1
    sph = Sphere(center=np.array([0.0, 0.0, 0.0]), radius=0.1)
    assert sph.check_capsule(np.array([0.2, 0.0, 0.0]), np.array([0.2, 0.0, 0.0]), 0.1 + 1e-9)
    assert not sph.check_capsule(np.array([0.2, 0.0, 0.0]), np.array([0.2, 0.0, 0.0]), 0.1 - 1e-5)


def test_capsule_tilted_segment_against_box_and_cylinder():
    """Tilted 3D segments closest near an edge/rim must match exact Euclidean distance."""
    box = Box(center=np.array([0.5, 0.5, 0.5]), size=np.array([0.2, 0.2, 0.2]))
    # Segment from (0.2, 0.5, 0.3) to (0.38, 0.5, 0.9); closest point to box [0.4, 0.6]^3
    # lies near edge (0.4, 0.5, 0.6) where ((x-0.4), (z-0.6)) . (0.18, 0.6) = 0 -> t = 0.216 / 0.3924
    p1 = np.array([0.2, 0.5, 0.3])
    p2 = np.array([0.38, 0.5, 0.9])
    t_star = (0.18 * 0.2 + 0.6 * 0.3) / (0.18**2 + 0.6**2)
    d_box = float(np.hypot(0.4 - (0.2 + 0.18 * t_star), (0.3 + 0.6 * t_star) - 0.6))
    assert box.check_capsule(p1, p2, d_box + 1e-6)
    assert not box.check_capsule(p1, p2, d_box - 1e-6)

    cyl = Cylinder(center=np.array([0.0, 0.0, 0.0]), radius=0.1, height=0.2)
    # Tilted segment passing near top rim at z=0.1, r=0.1:
    # From (0.15, 0.0, 0.2) to (0.25, 0.0, 0.0):
    # At t=0.5, pt=(0.20, 0.0, 0.10) -> dr=0.10, dz=0.0 -> dist=0.10.
    # Actually min distance is slightly less because moving toward z=0.1 reduces dz faster:
    # Exact min distance from line (0.15+0.1t, 0, 0.2-0.2t) to (0.1, 0, 0.1) is |(0.05, -0.1) x (0.1, -0.2)| / sqrt(0.05) = 0? No:
    # (0.15+0.1t - 0.1, 0.2-0.2t - 0.1) = (0.05+0.1t, 0.1-0.2t). Dot with (0.1, -0.2)=0 -> 0.005+0.01t - 0.02+0.04t=0 -> t=0.3!
    # At t=0.3: x=0.18 (dr=0.08), z=0.14 (dz=0.04) -> dist = sqrt(0.08^2 + 0.04^2) = sqrt(0.008) = 0.0894427
    cp1 = np.array([0.15, 0.0, 0.2])
    cp2 = np.array([0.25, 0.0, 0.0])
    d_exact = float(np.sqrt(0.08**2 + 0.04**2))
    assert cyl.check_capsule(cp1, cp2, d_exact + 1e-6)
    assert not cyl.check_capsule(cp1, cp2, d_exact - 1e-6)


# ---------------------------------------------------------------------------
# URDF wrist & full-link collision coverage tests (Issue #11)
# ---------------------------------------------------------------------------

def test_wrist_1_collision_detected_at_repro_config(robot):
    """Regression test for #11: sphere inside wrist_1 URDF cylinder must collide."""
    q = np.array([0.0, 0.0, 1.5, 0.0, 0.0, 0.0])
    T_w1 = robot._urdf_kinematics.link_transforms(q)["wrist_1_link"]
    center = (T_w1 @ np.array([0.0, 0.09315, 0.0, 1.0]))[:3]
    cm = ShapeCollisionManager(robot, [Sphere(center, 0.005)])
    assert cm.in_collision(q), "Obstacle inside wrist_1_link cylinder must be detected"


@pytest.mark.parametrize(
    "link_name,offset",
    [
        ("base_link", np.array([0.0, 0.0, 0.0125, 1.0])),
        ("shoulder_link", np.array([0.0, 0.0, 0.0, 1.0])),
        ("upper_arm_link", np.array([0.0, 0.0, 0.2125, 1.0])),
        ("forearm_link", np.array([0.0, 0.0, 0.196125, 1.0])),
        ("wrist_1_link", np.array([0.0, 0.09315, 0.0, 1.0])),
        ("wrist_2_link", np.array([0.0, 0.0, 0.0535, 1.0])),
        ("wrist_3_link", np.array([0.0, 0.0615, 0.0, 1.0])),
    ],
)
def test_every_urdf_collision_primitive_covered(robot, link_name, offset):
    """A 5 mm sphere at each URDF collision primitive center must trigger collision."""
    q = np.array([0.4, -0.8, 1.3, -0.6, 0.7, -0.3])
    T = robot._urdf_kinematics.link_transforms(q)[link_name]
    center = (T @ offset)[:3]
    cm = ShapeCollisionManager(robot, [Sphere(center, 0.005)])
    assert cm.in_collision(q), f"Missed collision at {link_name} primitive center"


def test_shape_collision_manager_tracks_shapes_reassignment_and_mutation(robot):
    """Cached dispatch must stay coherent when shapes list is reassigned or mutated."""
    q = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0])
    ee_pos = robot.fk(q)[:3, 3]
    cm = ShapeCollisionManager(robot)
    assert not cm.in_collision(q)

    # Mutate via .append()
    cm.shapes.append(Sphere(ee_pos, radius=0.05))
    assert cm.in_collision(q)

    # Reassign .shapes directly (pattern used in demos/04_collision_demo.py)
    cm.shapes = []
    assert not cm.in_collision(q)
    cm.shapes = [Box(ee_pos, np.array([0.1, 0.1, 0.1]))]
    assert cm.in_collision(q)
