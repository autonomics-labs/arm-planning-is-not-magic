"""CHOMP: plan by bending a whole path at once, downhill on a cost you can read (appendix A1).

Sampling planners (chapter 05) *search*: they try configurations until a chain of free ones joins the start to the
goal. CHOMP (Ratliff, Zucker, Bagnell and Srinivasa, ICRA 2009; Zucker et al., IJRR 2013) *optimises*: it starts
from a guess, often the straight line through obstacles, and moves every waypoint at once, downhill on

    cost(path) = smoothness(path) + obstacle_weight * obstacles(path)

- ``smoothness`` is the sum of squared steps between waypoints, a fixed quadratic: it pulls the path short and even;
- ``obstacles`` adds, for points along every collision capsule at every waypoint, a price that is zero beyond a
  clearance margin ``epsilon``, grows smoothly inside it, and grows linearly once the capsule is inside an obstacle;
- each step is *covariant*: the gradient is multiplied by the inverse of the smoothness matrix, which spreads one
  waypoint's push over its neighbours, so the path bends as a whole instead of one waypoint jumping out of line.

The obstacle gradient is chapter 02's geometric Jacobian: a point ``p`` on a link moves, for joint ``j``, with
velocity ``z_j x (p - o_j)``, so ``d cost / d q_j = sum over points of cost'(d) * grad d(p) . (z_j x (p - o_j))``.

The arm must also keep clear of itself: every capsule pair that the checker tests against each other pays the same
price for its exact distance (between the closest points of the two axes, minus both radii).

This is a teaching version, simplified on purpose: no arc-length weighting of the obstacle cost, and a fixed number
of iterations. What it keeps is what matters:
the result is only *reported* collision-free after the course's own checker has passed every 0.01 rad of it.
"""

from dataclasses import dataclass, field
from time import perf_counter
from typing import List, Optional, Sequence

import numpy as np

from core.collision_manager import Box, Cylinder, ShapeCollisionManager, Sphere

# ---------------------------------------------------------------------------
# 1. Signed distance: negative inside an obstacle, so its gradient also says "get out"
# ---------------------------------------------------------------------------

def _from_overhang(overhang: np.ndarray, directions: np.ndarray):
    """Signed distance and its gradient from per-axis overhangs: the box formula, used by all three shapes.

    overhang:   (P, k) how far each point sticks out past the shape along k directions (negative: inside);
    directions: (P, k, 3) the unit vector of each direction, pointing out of the shape.
    Outside, the distance is the length of the positive overhangs; inside, it's the largest (least negative)
    overhang, i.e. minus the depth to the nearest face.
    """
    outside = np.maximum(overhang, 0.0)
    length = np.linalg.norm(outside, axis=1)
    inside = overhang.max(axis=1)
    is_out = inside > 0.0
    weights = np.where(is_out[:, None], outside / np.where(is_out, length, 1.0)[:, None],
                       np.arange(overhang.shape[1]) == overhang.argmax(axis=1)[:, None])
    return np.where(is_out, length, inside), np.einsum("pk,pkc->pc", weights, directions)


def shape_signed_distance(shape, points: np.ndarray):
    """``(d, grad)`` from each point to one Sphere, Box or Cylinder: (P,) and (P, 3).

    A point exactly at the centre (or on the axis, or a mid-plane) has no single way out; it gets one anyway
    (+x, +z), so that CHOMP still pushes it.
    """
    v = points - shape.center
    if isinstance(shape, Sphere):
        n = np.linalg.norm(v, axis=1)
        out = np.where((n > 0.0)[:, None], v / np.where(n > 0.0, n, 1.0)[:, None], (0.0, 0.0, 1.0))
        return _from_overhang((n - shape.radius)[:, None], out[:, None, :])
    if isinstance(shape, Box):
        directions = np.where(v >= 0.0, 1.0, -1.0)[:, :, None] * np.eye(3)    # +-x, +-y, +-z toward the point
        return _from_overhang(np.abs(v) - shape.size / 2.0, directions)
    if isinstance(shape, Cylinder):                                     # axis along world z
        rho = np.linalg.norm(v[:, :2], axis=1)
        radial = np.zeros_like(v)
        radial[:, :2] = np.where((rho > 0.0)[:, None], v[:, :2] / np.where(rho > 0.0, rho, 1.0)[:, None], (1.0, 0.0))
        vertical = np.zeros_like(v)
        vertical[:, 2] = np.where(v[:, 2] >= 0.0, 1.0, -1.0)
        overhang = np.column_stack((rho - shape.radius, np.abs(v[:, 2]) - shape.height / 2.0))
        return _from_overhang(overhang, np.stack((radial, vertical), axis=1))
    raise TypeError(f"CHOMP has no signed distance for {type(shape).__name__}")


def signed_distance(points: np.ndarray, shapes: Sequence, floor_z: Optional[float] = None,
                    feels_floor: Optional[np.ndarray] = None):
    """Distance from each point to the nearest obstacle (or the floor), and the direction away from it.

    The world's signed distance is the minimum over its shapes, and its gradient is that of the nearest one.
    ``feels_floor`` (P,) says which points the floor applies to (the checker ignores it for the base and
    shoulder, which sit on the table by design).
    """
    d = np.full(len(points), np.inf)
    grad = np.zeros_like(points)
    if floor_z is not None:
        mask = np.ones(len(points), bool) if feels_floor is None else feels_floor
        d = np.where(mask, points[:, 2] - floor_z, np.inf)
        grad[mask] = (0.0, 0.0, 1.0)
    for shape in shapes:
        ds, gs = shape_signed_distance(shape, points)
        nearer = ds < d
        d = np.where(nearer, ds, d)
        grad[nearer] = gs[nearer]
    return d, grad


# ---------------------------------------------------------------------------
# 2. The body: points along every capsule, fixed in their link's frame
# ---------------------------------------------------------------------------

class BodyPoints:
    """Points along the axis of every collision capsule (the 8 chain capsules and the joint housings).

    A capsule is a segment swollen by its radius, so a point's clearance is ``signed distance - radius``. Points are
    spaced at most ``spacing`` apart along each capsule so that a thin obstacle can't hide between two of them.
    """

    def __init__(self, checker: ShapeCollisionManager, spacing: float = 0.03):
        robot = checker.robot
        self.kinematics = robot.kinematics
        q0 = np.zeros(robot.dof())
        starts, ends = robot.capsule_segments(q0)
        housing_links, housing_radii = robot.housings
        links = np.concatenate((robot.CAPSULE_LINKS, housing_links)).astype(int)
        radii = np.concatenate((checker.link_radii, housing_radii))
        floor = np.zeros(len(links), bool)
        floor[checker.floor_capsules] = checker.floor_z is not None
        frames = self._frames(q0)
        local, self.link, self.radius, self.feels_floor, capsule = [], [], [], [], []
        for c, (a, b, link, radius, on_floor) in enumerate(zip(starts, ends, links, radii, floor)):
            count = max(2, int(np.ceil(np.linalg.norm(b - a) / spacing)) + 1)
            world = a + np.linspace(0.0, 1.0, count)[:, None] * (b - a)
            to_link = np.linalg.inv(frames[link])
            local.append((to_link[:3, :3] @ world.T).T + to_link[:3, 3])
            self.link += [link] * count
            self.radius += [radius] * count
            self.feels_floor += [on_floor] * count
            capsule += [c] * count
        self.local = np.vstack(local)                                   # (P, 3), each in its own link's frame
        self.link, self.radius = np.array(self.link), np.array(self.radius)
        self.feels_floor = np.array(self.feels_floor)
        # Each capsule's axis runs from its first point to its last (both ends are points).
        capsule = np.array(capsule)
        self.first = np.array([np.flatnonzero(capsule == c)[0] for c in range(len(links))])
        self.last = np.array([np.flatnonzero(capsule == c)[-1] for c in range(len(links))])
        self.capsule_radius, self.capsule_link = radii, links
        pairs = np.array(checker.self_collision_pairs, dtype=int).reshape(-1, 2)
        self.pair_a, self.pair_b = pairs[:, 0], pairs[:, 1]          # the capsule pairs the checker tests
        # Joint j turns link j + 1 and everything after it: does joint j move point p?
        self.moved_by = self.link[:, None] > np.arange(robot.dof())[None, :]          # (P, 6)
        self.axes = np.array([joint.axis for joint in self.kinematics.joints], dtype=float)

    def _frames(self, q):
        return np.array(list(self.kinematics.link_transforms(q).values()))

    def locate(self, path):
        """For waypoints ``path`` (W, 6): world positions of the points (W, P, 3), and every joint's world axis
        and origin (W, 6, 3) each. All waypoints at once: one forward kinematics each, then array maths."""
        frames = np.array([self._frames(q) for q in np.atleast_2d(path)])          # (W, links, 4, 4)
        f = frames[:, self.link]
        points = np.einsum("wpij,pj->wpi", f[..., :3, :3], self.local) + f[..., :3, 3]
        joint_frames = frames[:, 1:len(self.axes) + 1]                  # the frame each joint turns
        axes = np.einsum("wjik,jk->wji", joint_frames[..., :3, :3], self.axes)
        return points, axes, joint_frames[..., :3, 3]


def closest_points(p1, q1, p2, q2):
    """Closest points of segments p1-q1 and p2-q2, for many pairs at once (Ericson, *Real-Time Collision
    Detection*, 5.1.9): ``(c1, c2)``, the same distance as the checker's segment_segment_distance. A segment of
    length zero is a point."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e = np.sum(d1 * d1, -1), np.sum(d2 * d2, -1)
    b, c, f = np.sum(d1 * d2, -1), np.sum(d1 * r, -1), np.sum(d2 * r, -1)
    tiny = 1e-12
    safe_a, safe_e = np.where(a > tiny, a, 1.0), np.where(e > tiny, e, 1.0)
    denom = a * e - b * b
    # s on the first segment: from the lines' closest approach (0 if parallel), then t on the second to match;
    # if t falls off its segment, clamp it and recompute s.
    s = np.where(denom > tiny * a * e, np.clip((b * f - c * e) / np.where(denom > 0.0, denom, 1.0), 0.0, 1.0), 0.0)
    t = (b * s + f) / safe_e
    s = np.where(t < 0.0, np.clip(-c / safe_a, 0.0, 1.0), np.where(t > 1.0, np.clip((b - c) / safe_a, 0.0, 1.0), s))
    t = np.clip(t, 0.0, 1.0)
    # Degenerate segments: a point on either side.
    s = np.where(a <= tiny, 0.0, np.where(e <= tiny, np.clip(-c / safe_a, 0.0, 1.0), s))
    t = np.where(e <= tiny, 0.0, np.where(a <= tiny, np.clip(f / safe_e, 0.0, 1.0), t))
    return p1 + s[..., None] * d1, p2 + t[..., None] * d2


# ---------------------------------------------------------------------------
# 3. CHOMP's obstacle cost: zero beyond epsilon, quadratic inside it, linear once touching
# ---------------------------------------------------------------------------

def hinge_cost(clearance: np.ndarray, epsilon: float):
    """CHOMP's cost of each clearance, and its slope. Continuous and differentiable at 0 and at epsilon."""
    cost = np.where(clearance < 0.0, epsilon / 2.0 - clearance,
                    np.where(clearance < epsilon, (clearance - epsilon) ** 2 / (2.0 * epsilon), 0.0))
    slope = np.where(clearance < 0.0, -1.0, np.where(clearance < epsilon, (clearance - epsilon) / epsilon, 0.0))
    return cost, slope


class ObstacleCost:
    """The obstacle term of one configuration and its gradient in joint space (via chapter 02's Jacobian)."""

    def __init__(self, checker: ShapeCollisionManager, epsilon: float = 0.05, spacing: float = 0.03,
                 self_epsilon: float = 0.02):
        self.checker, self.epsilon, self.self_epsilon = checker, epsilon, self_epsilon
        self.body = BodyPoints(checker, spacing)

    def _distances(self, points):
        """Signed distances and their gradients for body points (W, P, 3)."""
        w, p, _ = points.shape
        d, grad = signed_distance(points.reshape(-1, 3), self.checker.shapes, self.checker.floor_z,
                                  np.tile(self.body.feels_floor, w))
        return d.reshape(w, p), grad.reshape(w, p, 3)

    def clearances(self, q):
        """Clearance of every body point (P,) at one configuration: signed distance minus the capsule's radius."""
        return self._distances(self.body.locate(q)[0])[0][0] - self.body.radius

    def __call__(self, q):
        """The cost of one configuration: obstacles, floor and self."""
        return float(self.gradient(q)[0][0])

    def cost(self, path):
        """Obstacle, floor and self-collision cost of each waypoint (W,): ``gradient(path)[0]`` without the gradient.

        Gradient-free optimisers (STOMP, chapter 14) only need this, and it costs about half as much.
        """
        body = self.body
        points = body.locate(path)[0]
        d, _ = self._distances(points)
        cost = hinge_cost(d - body.radius, self.epsilon)[0].sum(axis=1)
        a, b = body.pair_a, body.pair_b
        c_a, c_b = closest_points(points[:, body.first[a]], points[:, body.last[a]],
                                  points[:, body.first[b]], points[:, body.last[b]])
        gap = np.linalg.norm(c_a - c_b, axis=2) - body.capsule_radius[a] - body.capsule_radius[b]
        return cost + hinge_cost(gap, self.self_epsilon)[0].sum(axis=1)

    def rows(self, path):
        """Every clearance of every waypoint, with its own Jacobian row: for solvers that linearise each one.

        Returns ``(clearance (W, R), jacobian (W, R, 6), margin (R,))``. The R rows are the body points
        (obstacles and floor, margin ``epsilon``) followed by the capsule pairs (self-collision, margin
        ``self_epsilon``). ``gradient`` is these rows weighted by the hinge slope and summed; the same chain rule,
        kept apart so a solver can use each one as a constraint.
        """
        body = self.body
        points, axes, origins = body.locate(path)
        d, grad_d = self._distances(points)
        velocity = np.cross(axes[:, None, :, :], points[:, :, None, :] - origins[:, None, :, :])   # (W, P, 6, 3)
        jacobian = np.einsum("wpc,wpjc->wpj", grad_d, velocity * body.moved_by[None, :, :, None])
        a, b = body.pair_a, body.pair_b
        c_a, c_b = closest_points(points[:, body.first[a]], points[:, body.last[a]],
                                  points[:, body.first[b]], points[:, body.last[b]])
        between = c_a - c_b
        length = np.linalg.norm(between, axis=2)
        u = between / np.where(length > 0.0, length, 1.0)[..., None]
        def material_velocity(c, capsules):
            moved = body.capsule_link[capsules][:, None] > np.arange(len(body.axes))[None, :]
            return np.cross(axes[:, None], c[:, :, None] - origins[:, None]) * moved[None, :, :, None]
        self_jacobian = np.einsum("wkc,wkjc->wkj", u, material_velocity(c_a, a) - material_velocity(c_b, b))
        gap = length - body.capsule_radius[a] - body.capsule_radius[b]
        margin = np.concatenate((np.full(d.shape[1], self.epsilon), np.full(len(a), self.self_epsilon)))
        return (np.concatenate((d - body.radius, gap), axis=1), np.concatenate((jacobian, self_jacobian), axis=1),
                margin)

    def gradient(self, path):
        """Obstacle cost of each waypoint (W,) and its gradient (W, 6), for waypoints ``path`` (W, 6).

        Joint j moves point p at z_j x (p - o_j) per rad/s (chapter 02), so d cost / d q_j is the sum over the
        points of cost'(clearance) * grad d(p) . (z_j x (p - o_j)). Joints that don't move p contribute nothing.
        """
        body = self.body
        points, axes, origins = body.locate(path)
        d, grad_d = self._distances(points)
        cost, slope = hinge_cost(d - body.radius, self.epsilon)                            # (W, P) each
        # Chain rule through the Jacobian: joint j moves point p at z_j x (p - o_j), if it moves p at all.
        velocity = np.cross(axes[:, None, :, :], points[:, :, None, :] - origins[:, None, :, :])   # (W, P, 6, 3)
        gradient = np.einsum("wp,wpc,wpjc->wj", slope, grad_d, velocity * body.moved_by[None, :, :, None])

        # Self-collision: the closest points c_a, c_b of two capsule axes. Their distance changes at u . (v_a - v_b),
        # where u points from c_b to c_a and v is the velocity of the arm's material at each closest point.
        a, b = body.pair_a, body.pair_b
        c_a, c_b = closest_points(points[:, body.first[a]], points[:, body.last[a]],
                                  points[:, body.first[b]], points[:, body.last[b]])           # (W, pairs, 3)
        between = c_a - c_b
        length = np.linalg.norm(between, axis=2)
        self_cost, self_slope = hinge_cost(length - body.capsule_radius[a] - body.capsule_radius[b], self.self_epsilon)
        u = between / np.where(length > 0.0, length, 1.0)[..., None]
        def material_velocity(c, capsules):                                                     # (W, pairs, 6, 3)
            moved = body.capsule_link[capsules][:, None] > np.arange(len(body.axes))[None, :]
            return np.cross(axes[:, None], c[:, :, None] - origins[:, None]) * moved[None, :, :, None]
        gradient += np.einsum("wk,wkc,wkjc->wj", self_slope, u, material_velocity(c_a, a) - material_velocity(c_b, b))
        return cost.sum(axis=1) + self_cost.sum(axis=1), gradient


# ---------------------------------------------------------------------------
# 4. The optimiser
# ---------------------------------------------------------------------------

@dataclass
class ChompResult:
    path: np.ndarray                     # (N, 6), both ends included
    collision_free: bool                 # checked by the collision checker at every 0.01 rad
    seconds: float
    cost_history: List[float] = field(default_factory=list)   # obstacle cost after each iteration


def resample(path, n: int) -> np.ndarray:
    """``n`` waypoints evenly spaced along ``path`` by joint-space arc length (ends kept exactly)."""
    path = np.asarray(path, dtype=float)
    s = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))))
    targets = np.linspace(0.0, s[-1], n)
    out = np.column_stack([np.interp(targets, s, path[:, j]) for j in range(path.shape[1])])
    out[0], out[-1] = path[0], path[-1]
    return out


def densify(path, step: float = 0.01) -> np.ndarray:
    """The path's straight segments sampled every ``step`` rad (at least), ends included."""
    path = np.asarray(path, dtype=float)
    pieces = [path[:1]]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        pieces.append(a + np.linspace(0.0, 1.0, n + 1)[1:, None] * (b - a))
    return np.vstack(pieces)


def path_is_free(checker: ShapeCollisionManager, path, step: float = 0.01) -> bool:
    return not any(checker.in_collision(q) for q in densify(path, step))


def chomp(checker: ShapeCollisionManager, start, goal, *, initial=None, waypoints: int = 40,
          iterations: int = 600, step: float = 0.5, obstacle_weight: float = 10.0, max_move: float = 0.05,
          epsilon: float = 0.05, self_epsilon: float = 0.02, check_step: float = 0.01) -> ChompResult:
    """Optimise a path from ``start`` to ``goal`` among ``checker``'s obstacles.

    initial:         the starting guess (any waypoints, resampled to ``waypoints``); default: the straight line.
    step:            gradient step size, in the covariant metric.
    obstacle_weight: how much clearance is worth against path length (lambda in the appendix).
    max_move:        trust region: no joint of any waypoint moves more than this per iteration [rad].
    epsilon:         clearance margin [m] from obstacles and the floor: closer than this costs, farther is free.
    self_epsilon:    the same between the arm's own capsules (smaller: some sit close by design).
    The result's ``collision_free`` comes from ``checker.in_collision`` every ``check_step`` rad along the
    returned path, never from the optimiser's own cost.
    """
    if waypoints < 3:
        raise ValueError(f"CHOMP needs at least 3 waypoints, one of them free to move (got {waypoints})")
    t0 = perf_counter()
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    guess = np.array([start, goal]) if initial is None else np.asarray(initial, dtype=float)
    path = resample(np.vstack([start, guess[1:-1], goal]) if len(guess) > 2 else guess, waypoints)
    obstacles = ObstacleCost(checker, epsilon, self_epsilon=self_epsilon)

    # Smoothness 0.5 * |K xi + e|^2: first differences of [start, xi, goal], per unit of path (scale = n + 1),
    # so the metric A = K^T K and its inverse stay O(1) whatever the number of waypoints.
    n = waypoints - 2
    scale = n + 1
    K = np.zeros((n + 1, n))
    K[np.arange(n), np.arange(n)] = scale
    K[np.arange(1, n + 1), np.arange(n)] = -scale
    e = np.zeros((n + 1, len(start)))
    e[0], e[-1] = -scale * start, scale * goal                          # the fixed ends' share of each difference
    A_inv = np.linalg.inv(K.T @ K)                                      # the covariant metric
    lower, upper = checker.robot.joint_limits()

    xi, history = path[1:-1].copy(), []
    for _ in range(iterations):
        costs, obstacle_grad = obstacles.gradient(xi)
        history.append(float(costs.sum()))
        smooth_grad = K.T @ (K @ xi + e)
        # A^-1 spreads each waypoint's push smoothly over its neighbours: the covariant step.
        update = step * A_inv @ (smooth_grad / scale ** 2 + obstacle_weight * obstacle_grad)
        biggest = np.abs(update).max()
        if biggest > max_move:                                          # trust region
            update *= max_move / biggest
        xi = np.clip(xi - update, lower, upper)
    history.append(float(obstacles.gradient(xi)[0].sum()))
    result = np.vstack([start, xi, goal])
    return ChompResult(result, path_is_free(checker, result, check_step), perf_counter() - t0, history)


class ChompPlanner:
    """CHOMP with the planners' interface: ``plan(start, goal)`` returns waypoints, or None if the optimised path
    still collides somewhere (CHOMP is local: it can get stuck, and then it says so)."""

    def __init__(self, checker: ShapeCollisionManager, **options):
        self.checker, self.options = checker, options
        self.last_result: Optional[ChompResult] = None

    def plan(self, start, goal, initial=None) -> Optional[List[np.ndarray]]:
        self.last_result = chomp(self.checker, start, goal, initial=initial, **self.options)
        return list(self.last_result.path) if self.last_result.collision_free else None
