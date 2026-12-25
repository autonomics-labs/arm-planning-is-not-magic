"""TrajOpt-lite: plan by solving a convex model of the problem again and again (chapter 14).

CHOMP prices clearance and follows the gradient. TrajOpt (Schulman, Duan, Ho, Lee, Awwal, Bradlow, Pan, Patil,
Goldberg and Abbeel, RSS 2013 and IJRR 2014) makes collision a *constraint*: every body point must stay at least
``margin`` from every obstacle. The constraint is not convex, so it is *convexified*: around the current path,

    clearance(q + dq)  ~  clearance(q) + J dq        (J: one row of ``ObstacleCost.rows`` per clearance)

and one iteration solves "stay short, keep every linearised clearance >= margin, move no joint more than ``trust``"
for the whole path at once. Then it asks the true clearances if that helped: if so, accept the step and grow the
trust region, if not, shrink it. While some clearance is still short of its margin, the penalty on it grows.

This is a teaching version, simplified on purpose:
- the paper's penalty is the L1 norm of the violations and its subproblem is a QP; here the penalty is the *square*
  of each violation (a squared hinge, still convex), so SciPy's ``least_squares`` solves each subproblem;
- the paper sweeps the convex hull of each moving link between two waypoints; here every body point's straight
  workspace segment between two waypoints is sampled at three interior points (``sweep``);
- the margin of a clearance that is short of it at EITHER fixed end (the start pose sits 0.55 cm above the slab) is
  lowered to the smaller of the two end clearances, for that body point (or capsule pair) at every waypoint, because
  the ends cannot move and a margin that no path reaches would make the penalty grow without end. The cost: that
  point's margin is weaker along the whole path, not only near the end. The final check still decides success.
The result is only *reported* collision-free after the course's own checker has passed every 0.01 rad of it.
"""

from time import perf_counter
from typing import List, Optional

import numpy as np
from scipy.optimize import least_squares

from core.collision_manager import ShapeCollisionManager
from planners.chomp import ChompResult, ObstacleCost, path_is_free, resample

SWEEP_ALPHAS = (0.25, 0.5, 0.75)


def _sweep_rows(obstacles: ObstacleCost, path: np.ndarray):
    """Clearance of each body point on its workspace segment between consecutive waypoints, and how it depends on them.

    Returns ``(clearance (W-1, P), jac_before (W-1, P, 6), jac_after (W-1, P, 6))``: the worst of ``SWEEP_ALPHAS``
    along the segment from waypoint k to k+1, and its Jacobian with respect to each of those two waypoints (the
    point at fraction a of the way moves (1 - a) of waypoint k's motion plus a of waypoint k+1's).
    """
    body = obstacles.body
    points, axes, origins = body.locate(path)
    velocity = np.cross(axes[:, None], points[:, :, None] - origins[:, None]) * body.moved_by[None, :, :, None]
    worst, alpha, direction = None, None, None
    for a in SWEEP_ALPHAS:
        d, grad = obstacles._distances((1 - a) * points[:-1] + a * points[1:])
        clearance = d - body.radius
        if worst is None:
            worst, alpha, direction = clearance, np.full(clearance.shape, a), grad
        else:
            lower = clearance < worst
            worst, alpha = np.where(lower, clearance, worst), np.where(lower, a, alpha)
            direction = np.where(lower[..., None], grad, direction)
    return (worst, (1 - alpha)[..., None] * np.einsum("wpc,wpjc->wpj", direction, velocity[:-1]),
            alpha[..., None] * np.einsum("wpc,wpjc->wpj", direction, velocity[1:]))


def trajopt(checker: ShapeCollisionManager, start, goal, *, initial=None, waypoints: int = 40, iterations: int = 30,
            sweep: bool = True, trust: float = 0.1, penalty: float = 10.0, penalty_growth: float = 3.0,
            penalty_max: float = 1e4, tolerance: float = 1e-4, epsilon: float = 0.05, self_epsilon: float = 0.02, sweep_margin: float = 0.02,
            check_step: float = 0.01) -> ChompResult:
    """Plan from ``start`` to ``goal`` among ``checker``'s obstacles by sequential convex optimisation.

    initial:        the starting guess (resampled to ``waypoints``); default: the straight line.
    sweep:          also keep the points' straight workspace segments between waypoints clear (continuous time).
    trust:          the trust region: no joint of any waypoint moves more than this per iteration [rad]; it grows
                    by 1.5 after a good step (up to 3x its start) and halves after a bad one.
    penalty:        the weight on each squared violation; it multiplies by ``penalty_growth`` (up to ``penalty_max``)
                    after every iteration that ends with a clearance more than 1 mm short of its margin.
                    Set ``penalty=penalty_max`` to hold it high from the start.
    tolerance:      stop early when a step lowers the merit by less than this fraction, once the penalty has stopped
                    growing (no clearance short, or it is at ``penalty_max``).
    The result's ``collision_free`` comes from ``checker.in_collision`` every ``check_step`` rad, never from the model.
    ``cost_history`` is the largest shortfall [m] of any clearance below its margin, after each iteration.
    """
    if waypoints < 3:
        raise ValueError(f"TrajOpt needs at least 3 waypoints, one of them free to move (got {waypoints})")
    t0 = perf_counter()
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    guess = np.array([start, goal]) if initial is None else np.asarray(initial, dtype=float)
    path = resample(np.vstack([start, guess[1:-1], goal]) if len(guess) > 2 else guess, waypoints)
    obstacles = ObstacleCost(checker, epsilon, self_epsilon=self_epsilon)
    n, joints = waypoints - 2, len(start)
    lower, upper = checker.robot.joint_limits()

    ends, _, margin = obstacles.rows(np.array([start, goal]))
    margin = np.clip(np.minimum(margin, ends.min(axis=0)), 0.0, None)          # a margin no path can reach is lowered
    n_points = len(obstacles.body.radius)
    sweep_floor = np.clip(np.minimum(sweep_margin, ends[:, :n_points].min(axis=0)), 0.0, None)

    # Smoothness 0.5 * |K xi + e|^2 as in CHOMP (first differences of [start, xi, goal], per unit of path).
    scale = n + 1
    K = np.zeros((n + 1, n))
    K[np.arange(n), np.arange(n)] = scale
    K[np.arange(1, n + 1), np.arange(n)] = -scale
    e = np.zeros((n + 1, joints))
    e[0], e[-1] = -scale * start, scale * goal
    smooth_jac = np.kron(K, np.eye(joints)) / np.sqrt(scale)

    def shortfalls(p):
        """The amount each clearance is short of its margin, (n, R), and the sweep's, (n + 1, P)."""
        short = np.maximum(margin[None] - obstacles.rows(p[1:-1])[0], 0.0)
        return short, (np.maximum(sweep_floor[None] - _sweep_rows(obstacles, p)[0], 0.0) if sweep else None)

    def merit(p, mu):
        short, swept = shortfalls(p)
        return (0.5 * np.sum((K @ p[1:-1] + e) ** 2) / scale + mu * (short ** 2).sum()
                + (mu * (swept ** 2).sum() if sweep else 0.0))

    def worst(p):
        short, swept = shortfalls(p)
        return max(short.max(), swept.max() if sweep else 0.0)

    short_limit = 2e-4                                                           # [m] a violation this small is zero
    mu, radius, history = penalty, trust, []
    for _ in range(iterations):
        x = path[1:-1]
        clearance, jac, _ = obstacles.rows(x)
        if sweep:
            s_clear, s_before, s_after = _sweep_rows(obstacles, path)
        # Only rows that could matter inside the trust region: linearised clearance below its margin somewhere in it.
        wi, ri = np.nonzero(clearance < margin[None] + 2 * radius * np.abs(jac).sum(-1))
        a_c, a_j, a_m = clearance[wi, ri], jac[wi, ri], margin[ri]
        columns = (wi[:, None] * joints + np.arange(joints)).ravel()
        if sweep:
            si, pi = np.nonzero(s_clear < sweep_floor[None] + radius * (np.abs(s_before).sum(-1) + np.abs(s_after).sum(-1)))
            b_c, b_f = s_clear[si, pi], sweep_floor[pi]
            b_before, b_after = s_before[si, pi], s_after[si, pi]

        def residual(dq):
            moves = dq.reshape(n, joints)
            out = [(K @ (x + moves) + e).ravel() / np.sqrt(scale),
                   np.sqrt(mu) * np.maximum(a_m - (a_c + np.einsum("aj,aj->a", a_j, moves[wi])), 0.0)]
            if sweep:
                padded = np.vstack((np.zeros((1, joints)), moves, np.zeros((1, joints))))
                linear = b_c + np.einsum("aj,aj->a", b_before, padded[si]) + np.einsum("aj,aj->a", b_after, padded[si + 1])
                out.append(np.sqrt(mu) * np.maximum(b_f - linear, 0.0))
            return np.concatenate(out)

        def jacobian(dq):
            moves = dq.reshape(n, joints)
            on = (a_m - (a_c + np.einsum("aj,aj->a", a_j, moves[wi])) > 0.0)
            blocks = [smooth_jac, np.zeros((len(wi), n * joints))]
            blocks[1][np.repeat(np.arange(len(wi)), joints), columns] = (-np.sqrt(mu) * on[:, None] * a_j).ravel()
            if sweep:
                padded = np.vstack((np.zeros((1, joints)), moves, np.zeros((1, joints))))
                linear = b_c + np.einsum("aj,aj->a", b_before, padded[si]) + np.einsum("aj,aj->a", b_after, padded[si + 1])
                active = (b_f - linear > 0.0)[:, None] * -np.sqrt(mu)
                block = np.zeros((len(si), n * joints))
                for k, (seg, vals) in enumerate(((si - 1, b_before), (si, b_after))):    # waypoint index = segment +- 1
                    ok = (seg >= 0) & (seg < n)
                    rows_k = np.flatnonzero(ok)
                    block[np.repeat(rows_k, joints), (seg[ok][:, None] * joints + np.arange(joints)).ravel()] += \
                        (active[ok] * vals[ok]).ravel()
                blocks.append(block)
            return np.vstack(blocks)

        solution = least_squares(residual, np.zeros(n * joints), jac=jacobian, bounds=(-radius, radius), max_nfev=6)
        trial = path.copy()
        trial[1:-1] = np.clip(x + solution.x.reshape(n, joints), lower, upper)
        before, after = merit(path, mu), merit(trial, mu)
        improved = after < before
        if improved:
            path, radius = trial, min(radius * 1.5, 3 * trust)
        else:
            radius *= 0.5
        history.append(float(worst(path)))
        if history[-1] > short_limit and mu < penalty_max:
            mu = min(mu * penalty_growth, penalty_max)
        elif improved and before - after < tolerance * before:             # settled, and the penalty can't grow further
            break
        if radius < 1e-3:
            break
    return ChompResult(path, path_is_free(checker, path, check_step), perf_counter() - t0, history)


class TrajOptPlanner:
    """TrajOpt-lite with the planners' interface: ``plan(start, goal)`` returns waypoints, or None if the path collides."""

    def __init__(self, checker: ShapeCollisionManager, **options):
        self.checker, self.options = checker, options
        self.last_result: Optional[ChompResult] = None

    def plan(self, start, goal, initial=None) -> Optional[List[np.ndarray]]:
        self.last_result = trajopt(self.checker, start, goal, initial=initial, **self.options)
        return list(self.last_result.path) if self.last_result.collision_free else None
