"""STOMP: plan by trying noisy copies of a path and moving toward the cheap ones (chapter 14).

CHOMP (appendix A1) needs the *gradient* of the cost. STOMP (Kalakrishnan, Chitta, Theodorou, Pastor and Schaal, ICRA
2011) needs only the cost: it never differentiates anything. Each iteration:

1. draw ``rollouts`` noisy copies of the path. The noise is smooth: it is drawn with covariance ``R^-1``, where
   ``R = A^T A`` and ``A`` takes second differences (accelerations), so a noisy path still looks like a path;
2. score every waypoint of every copy with the same cost CHOMP uses (``ObstacleCost.cost``) plus a smoothness share;
3. at each waypoint, turn the K scores into probabilities, cheap copies likely and dear ones unlikely, and move the
   waypoint by the probability-weighted average of the noise (``stomp_update``);
4. smooth that update with ``M = R^-1`` (columns scaled), so the path moves as a whole.

The current path is always one of the copies (zero noise), and the best path seen is the one returned, because noise keeps
jittering a path that has already settled. Like CHOMP, the result is only *reported* collision-free after the course's own
checker has passed every 0.01 rad of it.
"""

from time import perf_counter
from typing import List, Optional

import numpy as np

from core.collision_manager import ShapeCollisionManager
from planners.chomp import ChompResult, ObstacleCost, path_is_free, resample


def stomp_update(costs: np.ndarray, noise: np.ndarray, h: float = 10.0) -> np.ndarray:
    """The probability-weighted noise at every waypoint: ``sum_k P[k] * noise[k]``.

    costs: (K, T) the cost of each of K rollouts at each of T waypoints; noise: (K, T, J).
    ``P`` is, per waypoint, ``exp(-h * (cost - min) / (max - min))`` over the rollouts, normalised to sum to 1:
    the cheapest rollout gets weight 1 before normalising, the dearest ``exp(-h)``.
    """
    spread = costs.max(axis=0) - costs.min(axis=0)
    p = np.exp(-h * (costs - costs.min(axis=0)) / np.where(spread > 0.0, spread, 1.0))
    p /= p.sum(axis=0)
    return np.einsum("kt,ktj->tj", p, noise)


def stomp_path(waypoint_cost, start, goal, *, initial=None, waypoints: int = 40, iterations: int = 100,
               rollouts: int = 8, noise: float = 0.1, noise_decay: float = 1.0, h: float = 10.0,
               obstacle_weight: float = 10.0, bounds=None, seed: int = 0):
    """STOMP on any cost: ``waypoint_cost(q)`` maps waypoints (M, J) to one cost each (M,). No gradient is ever used.

    Returns ``(path, history)``: the best path seen (both ends included) and its ``waypoint_cost`` sum after each
    iteration. ``stomp`` below is this with the arm's obstacle cost; the same function plans among 2-D disks in the
    chapter's figure, or among costs that have no gradient at all (a count of colliding samples).
    """
    if waypoints < 3:
        raise ValueError(f"STOMP needs at least 3 waypoints, one of them free to move (got {waypoints})")
    rng = np.random.default_rng(seed)
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    guess = np.array([start, goal]) if initial is None else np.asarray(initial, dtype=float)
    theta = resample(np.vstack([start, guess[1:-1], goal]) if len(guess) > 2 else guess, waypoints)[1:-1]
    n, joints = theta.shape

    # R = A^T A with A the second differences of [start, theta, goal]: the noise covariance is R^-1, so noise is smooth.
    second = np.zeros((n, n + 2))
    for i in range(n):
        second[i, i:i + 3] = (1.0, -2.0, 1.0)
    cov = np.linalg.inv(second[:, 1:-1].T @ second[:, 1:-1])
    shape = np.linalg.cholesky(cov) / np.sqrt(np.diag(cov).max())           # the largest waypoint std is 1
    smoother = cov / cov.max(axis=0)[None, :] / n                           # M: R^-1 with every column peaking at 1/n

    def total(paths):
        """Per-rollout, per-waypoint cost (K, n): weighted obstacles plus each waypoint's share of path length."""
        k = len(paths)
        ends = np.concatenate((np.broadcast_to(start, (k, 1, joints)), paths, np.broadcast_to(goal, (k, 1, joints))), 1)
        steps = np.diff(ends, axis=1)
        share = 0.5 * ((steps[:, :-1] ** 2).sum(-1) + (steps[:, 1:] ** 2).sum(-1))
        return obstacle_weight * waypoint_cost(paths.reshape(-1, joints)).reshape(k, n) + (n + 1) * 0.5 * share

    history, sigma = [], noise
    best, best_total = theta, total(theta[None]).sum()
    for _ in range(iterations):
        history.append(float(waypoint_cost(theta).sum()))
        eps = sigma * np.einsum("ab,kbj->kaj", shape, rng.standard_normal((rollouts, n, joints)))
        eps = np.concatenate((np.zeros((1, n, joints)), eps))               # copy 0 is the current path
        theta = theta + smoother @ stomp_update(total(theta[None] + eps), eps, h)
        if bounds is not None:
            theta = np.clip(theta, *bounds)
        sigma *= noise_decay
        if (now := total(theta[None]).sum()) < best_total:                   # noise keeps jittering: keep the best
            best, best_total = theta, now
    history.append(float(waypoint_cost(best).sum()))
    return np.vstack([start, best, goal]), history


def stomp(checker: ShapeCollisionManager, start, goal, *, epsilon: float = 0.05, self_epsilon: float = 0.02,
          check_step: float = 0.01, **options) -> ChompResult:
    """STOMP on the arm: ``stomp_path`` with CHOMP's obstacle cost (``ObstacleCost.cost``), then the checker's verdict.

    ``options`` are ``stomp_path``'s: initial (the starting guess; default the straight line), waypoints, iterations,
    rollouts (noisy copies per iteration, plus the current path), noise (largest standard deviation [rad]),
    noise_decay (``noise`` is multiplied by this each iteration), h (how sharply cheap copies win), obstacle_weight,
    seed (the noise is random, so STOMP is only repeatable for a fixed seed).
    The result's ``collision_free`` comes from ``checker.in_collision`` every ``check_step`` rad, never from the cost.
    """
    t0 = perf_counter()
    obstacles = ObstacleCost(checker, epsilon, self_epsilon=self_epsilon)
    path, history = stomp_path(obstacles.cost, start, goal, bounds=checker.robot.joint_limits(), **options)
    return ChompResult(path, path_is_free(checker, path, check_step), perf_counter() - t0, history)


class StompPlanner:
    """STOMP with the planners' interface: ``plan(start, goal)`` returns waypoints, or None if the result collides."""

    def __init__(self, checker: ShapeCollisionManager, **options):
        self.checker, self.options = checker, options
        self.last_result: Optional[ChompResult] = None

    def plan(self, start, goal, initial=None) -> Optional[List[np.ndarray]]:
        self.last_result = stomp(self.checker, start, goal, initial=initial, **self.options)
        return list(self.last_result.path) if self.last_result.collision_free else None
