"""
Collision checking (docs/04_collision_checking.md).

One idea runs this whole file:

    The robot is a chain of CAPSULES (a line segment with a radius, like a sausage).
    A configuration q is in collision when some capsule gets closer to something than
    its radius. So every check is the same question:

        distance(capsule axis segment, thing) <= capsule radius ?

"Thing" is an obstacle shape (box, sphere, cylinder), the floor, or another capsule of
the same robot (self-collision).

Why capsules? The distance to a segment is cheap and exact, and a capsule hugs a robot link
much better than a box. Why exact distances instead of "sample a few points along the
link"? Because sampling misses thin obstacles that slip between the samples (issue #12).

The planner calls this thousands of times per query (it is OMPL's "is q valid?"), so the
work is vectorized with NumPy: one call handles every capsule against every shape of a type.
"""

import math
from abc import ABC, abstractmethod
from collections import deque
from typing import List, Optional, Sequence

import numpy as np

from core.robot_model import RobotModel

# Every ShapeCollisionManager.in_collision call made in this process, counted inside the method itself. The
# challenges' fewest-checks score reads it before and after an entry runs, so a check is counted however the entry
# reaches the method, even through a reference it took before counting started (#95).
CHECKS = [0]

# ---------------------------------------------------------------------------
# Obstacle shapes
# ---------------------------------------------------------------------------


class CollisionShape(ABC):
    """A solid, convex obstacle.

    A new shape only has to answer one question: how far is each point from me
    (0 if the point is inside)? Everything else follows from that:

    - ``segment_distances`` finds each capsule axis's closest approach by searching along
      the segment. The shape is convex, so distance along a straight line is a convex
      (bowl-shaped) function of position, and the search cannot get stuck in a false dip.
    - Shapes with a closed-form answer (Sphere, Box) override ``segment_distances`` to be
      exact and fast, handling every shape of their type in one NumPy call.
    - ``bounds`` (optional) gives an axis-aligned box around the shape, so the collision
      manager can skip the exact distance for shapes that are obviously far away.
    """

    def bounds(self):
        """(lowest corner, highest corner) of a box enclosing the shape.

        The default is "everywhere", which is always correct, just never lets a check be
        skipped. Override it for speed.
        """
        return np.full(3, -np.inf), np.full(3, np.inf)

    @abstractmethod
    def distance_to_points(self, points: np.ndarray) -> np.ndarray:
        """Distance from each point (array of shape (..., 3)) to this solid shape, 0 inside."""

    @classmethod
    def segment_distances(cls, shapes: Sequence["CollisionShape"], p1: np.ndarray,
                          p2: np.ndarray, max_distance: float = np.inf) -> np.ndarray:
        """Distance from every segment p1[j] -> p2[j] to every shape: array (len(shapes), N).

        Distances above ``max_distance`` only need to be reported as "too far" (any value
        > max_distance), which lets far-away segments skip the search.

        Default: a golden-section search for each segment's closest point.
          1. Skip what is clearly far. Moving along a segment changes the distance at most as
             fast as you move, so no point of a segment is closer than
             distance(midpoint) - half_length.
          2. For the rest, keep a bracket [lo, hi] that must contain the closest point and
             shrink it by 0.618 per step, reusing one probe each time; 35 steps leave about
             5e-8 of the segment.
        """
        p1, p2 = np.asarray(p1, dtype=float), np.asarray(p2, dtype=float)
        g = (np.sqrt(5.0) - 1.0) / 2.0
        result = np.empty((len(shapes), len(p1)))
        for k, shape in enumerate(shapes):
            mid_distance = shape.distance_to_points((p1 + p2) / 2.0)
            half_length = np.linalg.norm(p2 - p1, axis=-1) / 2.0
            result[k] = mid_distance                          # step 1: good enough if far
            near = np.flatnonzero(mid_distance - half_length <= max_distance)
            if near.size == 0:
                continue
            a_pts, b_pts = p1[near], p2[near]

            def dist_at(t, shape=shape, a_pts=a_pts, b_pts=b_pts):
                return shape.distance_to_points(a_pts + t[:, None] * (b_pts - a_pts))

            lo, hi = np.zeros(near.size), np.ones(near.size)
            x1, x2 = hi - g, lo + g                           # two probes inside [lo, hi]
            f1, f2 = dist_at(x1), dist_at(x2)
            for _ in range(35):
                left = f1 <= f2                  # minimum is left of x2: drop (x2, hi]
                hi, lo = np.where(left, x2, hi), np.where(left, lo, x1)   # else drop [lo, x1)
                # Thanks to the golden ratio, the surviving probe is one of the new probes;
                # only one new distance is needed per step.
                kept_x, kept_f = np.where(left, x1, x2), np.where(left, f1, f2)
                new_x = np.where(left, hi - g * (hi - lo), lo + g * (hi - lo))
                new_f = dist_at(new_x)
                x1, f1 = np.where(left, new_x, kept_x), np.where(left, new_f, kept_f)
                x2, f2 = np.where(left, kept_x, new_x), np.where(left, kept_f, new_f)
            ends = np.minimum(dist_at(np.zeros(near.size)), dist_at(np.ones(near.size)))
            result[k, near] = np.minimum(np.minimum(f1, f2), ends)
        return result

    # Convenience checks used by demos and tests ---------------------------------

    def check_point(self, point: np.ndarray) -> bool:
        """True if the point is inside (or on the surface of) the shape."""
        return bool(self.distance_to_points(np.asarray(point, dtype=float)) <= 0.0)

    def check_capsule(self, p1: np.ndarray, p2: np.ndarray, radius: float) -> bool:
        """True if the capsule (segment p1 -> p2 with this radius) touches the shape."""
        p1 = np.asarray(p1, dtype=float).reshape(1, 3)
        p2 = np.asarray(p2, dtype=float).reshape(1, 3)
        return bool(type(self).segment_distances([self], p1, p2, radius)[0, 0] <= radius)

    def get_type(self) -> str:
        """Short name of the shape, e.g. 'box'."""
        return type(self).__name__.lower()


class Sphere(CollisionShape):
    """Solid sphere."""

    def __init__(self, center: np.ndarray, radius: float):
        self.center = np.array(center, dtype=float)
        self.radius = float(radius)

    def bounds(self):
        return self.center - self.radius, self.center + self.radius

    def distance_to_points(self, points: np.ndarray) -> np.ndarray:
        return np.maximum(np.linalg.norm(points - self.center, axis=-1) - self.radius, 0.0)

    @classmethod
    def segment_distances(cls, shapes, p1, p2, max_distance=np.inf):
        """Exact. The point of a segment closest to a sphere is the one closest to its center:
        project the center onto the segment's line and clamp to the segment's ends."""
        centers = np.array([s.center for s in shapes])[:, None, :]       # (S, 1, 3)
        radii = np.array([s.radius for s in shapes])[:, None]            # (S, 1)
        d = p2 - p1                                                      # (N, 3)
        dd = np.sum(d * d, axis=-1)                                      # 0 for a point
        t = np.sum((centers - p1) * d, axis=-1) / np.where(dd > 0.0, dd, 1.0)
        closest = p1 + np.clip(t, 0.0, 1.0)[..., None] * d               # (S, N, 3)
        return np.maximum(np.linalg.norm(closest - centers, axis=-1) - radii, 0.0)


class Box(CollisionShape):
    """Solid axis-aligned box."""

    def __init__(self, center: np.ndarray, size: np.ndarray):
        self.center = np.array(center, dtype=float)
        self.size = np.array(size, dtype=float)
        self.min_corner = self.center - self.size / 2.0
        self.max_corner = self.center + self.size / 2.0

    def bounds(self):
        return self.min_corner, self.max_corner

    def distance_to_points(self, points: np.ndarray) -> np.ndarray:
        # On each axis: how far the point sticks out past the box (0 if within that slab).
        overhang = np.maximum(np.maximum(self.min_corner - points, points - self.max_corner), 0.0)
        return np.linalg.norm(overhang, axis=-1)

    @classmethod
    def segment_distances(cls, shapes, p1, p2, max_distance=np.inf):
        """Exact segment-to-box distance for every box and every segment at once.

        Walk along the segment x(t) = p1 + t*d. On each axis the overhang past the box is
        piecewise linear in t: its formula changes only where x(t) crosses one of the box's
        six face planes. Cut [0, 1] at those crossings. Inside each piece the squared distance
        is an ordinary quadratic in t, so its minimum is the quadratic's stationary point,
        clamped to the piece. The answer is the smallest of the per-piece minima.
        """
        lo = np.array([s.min_corner for s in shapes])[:, None, :]        # (S, 1, 3)
        hi = np.array([s.max_corner for s in shapes])[:, None, :]
        d = p2 - p1                                                      # (N, 3)
        moving = d != 0.0                    # a coordinate that never changes crosses nothing
        safe_d = np.where(moving, d, 1.0)

        # 1. Cut points: where the segment crosses each face plane (clamped into [0, 1]).
        crossings = np.where(moving, (lo - p1) / safe_d, 0.0), np.where(moving, (hi - p1) / safe_d, 0.0)
        S, N = lo.shape[0], len(p1)
        cuts = np.sort(np.concatenate(
            [np.zeros((S, N, 1)), np.clip(np.concatenate(crossings, axis=-1), 0.0, 1.0),
             np.ones((S, N, 1))], axis=-1))
        a, b = cuts[..., :-1], cuts[..., 1:]                             # 7 pieces: (S, N, 7)

        # 2. On each piece, which face (if any) is the point outside of, per axis?
        #    Test at the middle of the piece; nan means "within the slab on this axis".
        lo4, hi4 = lo[:, :, None, :], hi[:, :, None, :]
        mid = p1[:, None, :] + ((a + b) / 2.0)[..., None] * d[:, None, :]    # (S, N, 7, 3)
        face = np.where(mid < lo4, lo4, np.where(mid > hi4, hi4, np.nan))
        outside = ~np.isnan(face)

        # 3. On the piece, squared distance = sum over outside axes of (p1 + t*d - face)^2.
        #    Setting its derivative to 0: t* = -sum((p1 - face) * d) / sum(d * d).
        offset = np.where(outside, p1[:, None, :] - face, 0.0)
        slope = np.where(outside, d[:, None, :], 0.0)
        num, den = -np.sum(offset * slope, axis=-1), np.sum(slope * slope, axis=-1)
        t_star = np.where(den > 0.0, num / np.where(den > 0.0, den, 1.0), a)
        t_star = np.clip(t_star, a, b)

        # 4. Distance at each piece's best point; keep the smallest.
        points = p1[:, None, :] + t_star[..., None] * d[:, None, :]
        overhang = np.maximum(np.maximum(lo4 - points, points - hi4), 0.0)
        return np.min(np.linalg.norm(overhang, axis=-1), axis=-1)


class Cylinder(CollisionShape):
    """Solid cylinder with its axis along world Z.

    Segment-to-cylinder distance has no neat closed form, so this shape just says how far a
    point is and relies on the default search in CollisionShape.segment_distances.
    """

    def __init__(self, center: np.ndarray, radius: float, height: float):
        self.center = np.array(center, dtype=float)
        self.radius = float(radius)
        self.height = float(height)
        self.z_min = float(self.center[2] - self.height / 2.0)
        self.z_max = float(self.center[2] + self.height / 2.0)

    def bounds(self):
        r = np.array([self.radius, self.radius, self.height / 2.0])
        return self.center - r, self.center + r

    def distance_to_points(self, points: np.ndarray) -> np.ndarray:
        # Outside the round wall (radially) and/or beyond a flat cap (vertically).
        radial = np.linalg.norm(points[..., :2] - self.center[:2], axis=-1) - self.radius
        vertical = np.maximum(self.z_min - points[..., 2], points[..., 2] - self.z_max)
        return np.hypot(np.maximum(radial, 0.0), np.maximum(vertical, 0.0))


# ---------------------------------------------------------------------------
# Self-collision: capsule vs capsule
# ---------------------------------------------------------------------------


# Tolerances for segment_segment_distance's degenerate cases, in its own terms:
_POINT_LENGTH_SQ = 1e-12    # squared length [m^2]: shorter than 1e-6 m counts as a point
_PARALLEL_SIN_SQ = 1e-12    # sin^2 of the angle: within 1e-6 rad counts as parallel


def segment_segment_distance(p1, q1, p2, q2) -> float:
    """Closest distance between segment p1 -> q1 and segment p2 -> q2 (3D points).

    Points on the segments are p1 + s*d1 and p2 + t*d2 with s, t in [0, 1]. The squared gap
    is a quadratic in (s, t). Find the best s with t free, clamp it, take the best t for that
    s, and if t falls off its segment, pin t to that end and re-solve s
    (Ericson, "Real-Time Collision Detection", section 5.1.9).

    Degenerate cases, each with its own tolerance (see the constants below):

    - A segment shorter than 1 micrometre is treated as a point and projected onto the other
      segment. That changes the answer by at most its length.
    - Segments within 1 microradian of parallel have no unique closest pair. Then s = 0 is
      as good as any (t is clamped and s re-solved below), within length * 1e-6. The test is
      relative, sin^2(angle) = (a*e - b^2) / (a*e): an absolute test on a*e - b^2 also calls a
      short segment "parallel" at right angles, which put a 2 um segment touching a 0.5 m one
      0.5 m away (issue #79).

    Plain Python floats on purpose (pass points as lists or tuples, e.g. rows of
    ``points.tolist()``): self-collision only ever asks about a handful of pairs, and for so
    few, Python arithmetic beats NumPy's per-call overhead (about 4x here).
    """
    d1, d2, r = _sub(q1, p1), _sub(q2, p2), _sub(p1, p2)
    a, e, b = _dot(d1, d1), _dot(d2, d2), _dot(d1, d2)
    c, f = _dot(d1, r), _dot(d2, r)

    if a <= _POINT_LENGTH_SQ and e <= _POINT_LENGTH_SQ:     # both are points
        s = t = 0.0
    elif a <= _POINT_LENGTH_SQ:                             # first is a point: project it
        s, t = 0.0, _clamp01(f / e)
    elif e <= _POINT_LENGTH_SQ:                             # second is a point: project it
        s, t = _clamp01(-c / a), 0.0
    else:
        denom = a * e - b * b                               # = a*e*sin^2(angle)
        parallel = denom <= _PARALLEL_SIN_SQ * a * e
        s = 0.0 if parallel else _clamp01((b * f - c * e) / denom)
        t = (b * s + f) / e
        if t < 0.0:
            t, s = 0.0, _clamp01(-c / a)
        elif t > 1.0:
            t, s = 1.0, _clamp01((b - c) / a)

    gap = (r[0] + s * d1[0] - t * d2[0], r[1] + s * d1[1] - t * d2[1], r[2] + s * d1[2] - t * d2[2])
    return math.sqrt(_dot(gap, gap))


def _sub(u, v):
    return (u[0] - v[0], u[1] - v[1], u[2] - v[2])


def _dot(u, v):
    return u[0] * v[0] + u[1] * v[1] + u[2] * v[2]


def _clamp01(x):
    return 0.0 if x < 0.0 else 1.0 if x > 1.0 else x


def segment_segment_distance_batch(p1, q1, p2, q2) -> np.ndarray:
    """``segment_segment_distance`` for arrays of segments (shape (..., 3) each): the same Ericson algorithm and
    the same degenerate-case tolerances, with ``np.where`` in place of ``if`` so one call handles them all."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, b = (d1 * d1).sum(-1), (d2 * d2).sum(-1), (d1 * d2).sum(-1)
    c, f = (d1 * r).sum(-1), (d2 * r).sum(-1)
    pt1, pt2 = a <= _POINT_LENGTH_SQ, e <= _POINT_LENGTH_SQ
    safe_a, safe_e = np.where(pt1, 1.0, a), np.where(pt2, 1.0, e)
    denom = a * e - b * b
    parallel = denom <= _PARALLEL_SIN_SQ * a * e
    s = np.where(parallel, 0.0, np.clip((b * f - c * e) / np.where(parallel, 1.0, denom), 0.0, 1.0))
    t = (b * s + f) / safe_e
    s = np.where(t < 0.0, np.clip(-c / safe_a, 0.0, 1.0), np.where(t > 1.0, np.clip((b - c) / safe_a, 0.0, 1.0), s))
    t = np.clip(t, 0.0, 1.0)
    # A segment shorter than a micrometre is a point: the other segment is projected onto.
    s = np.where(pt1, 0.0, np.where(pt2, np.clip(-c / safe_a, 0.0, 1.0), s))
    t = np.where(pt2, 0.0, np.where(pt1, np.clip(f / safe_e, 0.0, 1.0), t))
    return np.linalg.norm(r + s[..., None] * d1 - t[..., None] * d2, axis=-1)


def self_collision_pairs(link_lengths: Sequence[float], radii: Sequence[float]) -> np.ndarray:
    """Capsule index pairs (i, j) to check for self-collision.

    Some pairs touch in every configuration, so checking them would make every configuration
    "in collision". They form the "allowed collision matrix" and are skipped. Both rules are
    geometric facts, not tuning:

    - Neighbours (i, i+1) share a joint, so they always touch.
    - Capsules i and i+2 hang off the two ends of link i+1. If that link is shorter than their
      two radii added up, they overlap whatever the joints do (the UR5's short, fat wrist).

    A test samples random configurations and checks these are exactly the pairs that always
    touch. MoveIt's Setup Assistant builds the same kind of matrix by sampling.
    """
    n = len(radii)

    def always_touch(i, j):
        if j == i + 1:
            return True
        return j == i + 2 and link_lengths[i + 1] <= radii[i] + radii[j]

    return np.array([(i, j) for i in range(n) for j in range(i + 1, n) if not always_touch(i, j)])


def _capsule_boxes(starts, ends, radii):
    """Axis-aligned box (lo, hi) around each capsule starts[k] -> ends[k] (arrays (K, 3)), radius radii[k]."""
    lo = (np.minimum(starts, ends) - radii[:, None]).tolist()
    hi = (np.maximum(starts, ends) + radii[:, None]).tolist()
    return list(zip(lo, hi))


def _boxes_overlap(lo1, hi1, lo2, hi2) -> bool:
    """True if two axis-aligned boxes overlap (touching counts)."""
    return (lo1[0] <= hi2[0] and lo2[0] <= hi1[0] and lo1[1] <= hi2[1] and lo2[1] <= hi1[1]
            and lo1[2] <= hi2[2] and lo2[2] <= hi1[2])


# ---------------------------------------------------------------------------
# Collision managers
# ---------------------------------------------------------------------------


class CollisionManager(ABC):
    """Answers one question for the planner: is configuration q in collision?"""

    @abstractmethod
    def in_collision(self, q: np.ndarray) -> bool:
        """True if configuration q (shape (dof,)) is in collision."""


class NullCollisionManager(CollisionManager):
    """An empty world: nothing ever collides. Handy for planner experiments."""

    def in_collision(self, q: np.ndarray) -> bool:
        return False


class ShapeCollisionManager(CollisionManager):
    """Robot capsules vs. obstacle shapes, the floor, and each other.

    Args:
        robot_model: provides ``link_positions(q)`` -> (K+1, 3) points along the arm (each
            consecutive pair is one capsule's axis) and ``link_radii`` -> (K,) radii.
        shapes: obstacles. ``self.shapes`` is a plain list you may append to or replace.
        self_collision: also check capsules that are not neighbours against each other.
        floor_z: height of the floor, or None for no floor. The base and shoulder capsules
            are never checked against it: joint 1 only spins them about the vertical axis, so
            their height never changes; they sit on the table by design.

    A robot may also have joint-housing capsules (``capsule_segments`` and ``housings``, as the
    UR5 does): short capsules fixed to a link where the real arm bulges out past the chain
    capsules, e.g. the elbow. They are checked like any other capsule.
        link_radii: override the robot's chain-capsule radii (the joint housings keep theirs).
        log_size: how many recent collisions to remember (older ones drop off).
    """

    def __init__(self, robot_model: RobotModel, shapes: Optional[List[CollisionShape]] = None,
                 *, self_collision: bool = True, floor_z: Optional[float] = 0.0,
                 link_radii: Optional[Sequence[float]] = None, log_size: int = 100):
        self.robot = robot_model
        self.shapes = list(shapes) if shapes is not None else []
        self.self_collision = self_collision
        self.floor_z = floor_z
        self._link_radii = None if link_radii is None else np.asarray(link_radii, dtype=float)
        # Link lengths are fixed (rigid links), so measure them once, at any configuration.
        home = np.asarray(robot_model.link_positions(np.zeros(robot_model.dof())), dtype=float)
        lengths = np.linalg.norm(np.diff(home, axis=0), axis=1)
        self._self_pairs = self_collision_pairs(lengths, self.link_radii)
        if not getattr(getattr(robot_model, "kinematics", None), "is_ur_layout", True):
            # Another chain (#157) has a corner connector on most links, so capsule indices don't say which links
            # meet. Skip the pairs MoveIt's Setup Assistant disables as "Adjacent" (on the same or neighbouring links:
            # they share a joint) and as "Default" (overlapping in the zero pose: on the SO-101, capsules either side
            # of its short shoulder and wrist brackets, which overlap in every pose; tests/test_so101.py samples it).
            # The UR keeps the rule above, unchanged.
            links, radii = robot_model.CAPSULE_LINKS, self.link_radii
            starts, ends = robot_model.capsule_segments(np.zeros(robot_model.dof()))
            self._self_pairs = np.array(
                [(i, j) for i, j in self._self_pairs.tolist() if abs(links[i] - links[j]) >= 2
                 and segment_segment_distance(starts[i], ends[i], starts[j], ends[j]) > radii[i] + radii[j]],
                dtype=int).reshape(-1, 2)
        self._self_pairs_list = self._self_pairs.tolist()      # Python ints: fast to loop over

        # Joint housings (#86). A housing sits on a joint, so it touches the capsules of its own
        # link and of the next link by design: check it only against links 2 or more joints away.
        n = len(lengths)
        self._housing_radii, self._housing_pairs = np.zeros(0), []
        # The base and the shoulder (links 0 and 1) never move up or down. The UR's are capsules 0 and 1; another
        # chain names its own (CAPSULE_LINKS: which link each capsule rides on).
        chain_links = getattr(robot_model, "CAPSULE_LINKS", range(n))
        self._floor_capsules = [k for k in range(n) if chain_links[k] >= 2]
        if hasattr(robot_model, "capsule_segments"):
            housing_links, self._housing_radii = robot_model.housings
            links = list(robot_model.CAPSULE_LINKS) + list(housing_links)
            self._housing_pairs = [(a, b) for b in range(n, len(links)) for a in range(b)
                                   if abs(links[a] - links[b]) >= 2]
            self._floor_capsules += [n + h for h, link in enumerate(housing_links) if link >= 2]
        # Rigid links: the radii and the pairs to check never change, so build them once.
        self._radii = np.concatenate((self.link_radii, self._housing_radii))
        self._all_self_pairs = self._self_pairs_list + self._housing_pairs
        self.collision_log = deque(maxlen=log_size)

    @property
    def link_radii(self) -> np.ndarray:
        """Capsule radii: the override if given, else the robot's own (from its URDF)."""
        if self._link_radii is not None:
            return self._link_radii
        return np.asarray(self.robot.link_radii, dtype=float)

    @property
    def floor_capsules(self) -> List[int]:
        """Indices of the capsules checked against the floor (chain capsules first, then housings)."""
        return list(self._floor_capsules)

    @property
    def self_collision_pairs(self) -> List[tuple]:
        """The capsule pairs checked against each other, as ``(a, b)`` indices; empty without self-collision."""
        return [tuple(pair) for pair in self._all_self_pairs] if self.self_collision else []

    def add_shape(self, shape: CollisionShape):
        self.shapes.append(shape)

    def clear_shapes(self):
        self.shapes = []
        self.collision_log.clear()

    def in_collision(self, q: np.ndarray) -> bool:
        CHECKS[0] += 1
        if len(self._housing_radii):                               # chain capsules, then housings
            p1, p2 = self.robot.capsule_segments(q)
        else:
            points = np.asarray(self.robot.link_positions(q), dtype=float)
            p1, p2 = points[:-1], points[1:]                       # capsule k: p1[k] -> p2[k]
        radii = self._radii

        # Every check below is two-phase, like real collision libraries (FCL, Bullet):
        #   broadphase  - compare cheap axis-aligned bounding boxes, drop pairs that are far apart;
        #   narrowphase - compute exact distances only for the pairs that survive.
        # Most configurations a planner tries are nowhere near most obstacles, so the
        # broadphase does nearly all the work. It compares a handful of tiny boxes, and for
        # that little arithmetic NumPy's per-call overhead costs more than the math itself,
        # so the boxes are plain Python floats; the narrowphase stays vectorized.
        starts, ends, r = p1.tolist(), p2.tolist(), radii.tolist()
        caps = _capsule_boxes(p1, p2, radii)                       # caps[k] = (lo, hi)

        # Floor: a capsule's lowest point is its lower endpoint minus its radius. Skip the
        # base and shoulder capsules (0 and 1): their height is fixed, they sit on the table.
        if self.floor_z is not None:
            for k in self._floor_capsules:
                if caps[k][0][2] < self.floor_z:
                    return self._hit(q, p1[k], p2[k], radii[k], "floor")

        # Obstacles. Broadphase: which capsules' boxes overlap each shape's box?
        by_type = {}                        # shape type -> (shapes near the arm, their capsules)
        for shape in self.shapes:
            lo, hi = (np.asarray(corner, dtype=float).tolist() for corner in shape.bounds())
            near = [k for k, (c_lo, c_hi) in enumerate(caps) if _boxes_overlap(lo, hi, c_lo, c_hi)]
            if near:
                group, capsules = by_type.setdefault(type(shape), ([], set()))
                group.append(shape)
                capsules.update(near)
        # Narrowphase: exact distances, one vectorized call per shape type, for only the
        # capsules some shape of that type came near.
        for shape_type, (group, capsules) in by_type.items():
            ks = sorted(capsules)
            touching = shape_type.segment_distances(group, p1[ks], p2[ks], radii[ks].max()) <= radii[ks]
            if touching.any():
                s, j = np.argwhere(touching)[0]
                k = ks[j]
                return self._hit(q, p1[k], p2[k], radii[k], group[s].get_type())

        # Self: capsule pairs that are not neighbours. Same broadphase, then exact distance.
        if self.self_collision:
            for a, b in self._all_self_pairs:
                if _boxes_overlap(*caps[a], *caps[b]) and segment_segment_distance(
                        starts[a], ends[a], starts[b], ends[b]) <= r[a] + r[b]:
                    return self._hit(q, p1[a], p2[a], radii[a], "self")

        return False

    def in_collision_batch(self, Q: np.ndarray) -> np.ndarray:
        """``in_collision`` for B configurations at once: ``Q`` is (B, dof), the result a (B,) bool array (chapter 15).

        The same two-phase check, with the loop over configurations moved inside NumPy: floor, then one AABB
        broadphase for all (configuration, capsule) pairs, then exact distances for the survivors only. It agrees
        with ``in_collision`` on every configuration (tests/test_batch_collision.py) but does not touch the
        collision log or ``CHECKS``: it is a measuring tool, not a second implementation of the contract.
        """
        Q = np.asarray(Q, dtype=float)
        if len(Q) == 0:
            return np.zeros(0, dtype=bool)
        if hasattr(self.robot, "capsule_segments_batch") and len(self._housing_radii):
            p1, p2 = self.robot.capsule_segments_batch(Q)
        else:                                                      # a robot without batch kinematics: loop FK
            points = np.array([self.robot.link_positions(q) for q in Q]).reshape(len(Q), -1, 3)
            p1, p2 = points[:, :-1], points[:, 1:]
        radii, hit = self._radii, np.zeros(len(Q), dtype=bool)
        lo = np.minimum(p1, p2) - radii[None, :, None]             # every capsule's AABB: (B, K, 3)
        hi = np.maximum(p1, p2) + radii[None, :, None]

        if self.floor_z is not None and self._floor_capsules:
            hit |= (lo[:, self._floor_capsules, 2] < self.floor_z).any(axis=1)

        for shape in self.shapes:                                  # broadphase, then narrowphase on survivors
            s_lo, s_hi = (np.asarray(corner, dtype=float) for corner in shape.bounds())
            b, k = np.nonzero(((lo <= s_hi) & (hi >= s_lo)).all(axis=-1) & ~hit[:, None])
            if len(b):
                d = type(shape).segment_distances([shape], p1[b, k], p2[b, k], radii.max())[0]
                hit[b[d <= radii[k]]] = True

        if self.self_collision and self._all_self_pairs:
            pairs = np.asarray(self._all_self_pairs)
            a, c = pairs[:, 0], pairs[:, 1]
            near = ((lo[:, a] <= hi[:, c]) & (hi[:, a] >= lo[:, c])).all(axis=-1) & ~hit[:, None]
            b, i = np.nonzero(near)
            if len(b):
                d = segment_segment_distance_batch(p1[b, a[i]], p2[b, a[i]], p1[b, c[i]], p2[b, c[i]])
                hit[b[d <= radii[a[i]] + radii[c[i]]]] = True
        return hit

    def _hit(self, q, a, b, radius, what: str) -> bool:
        """Remember the collision (the log is bounded) and report it."""
        self.collision_log.append({"config": np.array(q, dtype=float), "segment": (a, b),
                                   "radius": float(radius), "shape_type": what})
        return True

    def get_collision_log(self) -> List[dict]:
        """Recent collisions, oldest first. Keys: config, segment, radius, shape_type."""
        return list(self.collision_log)

    def clear_log(self):
        self.collision_log.clear()
