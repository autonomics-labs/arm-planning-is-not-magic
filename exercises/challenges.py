"""Challenges: open-ended problems with a score. Edit exercises/my_challenges.py, then run

    python -m exercises challenge

The scorer runs your entries on fixed scenes, rejects anything invalid (a path through an
obstacle, a trajectory that breaks the limits), and prints a scoreboard next to "par":
the score of the repo's own reference entry (exercises/solutions/my_challenges.py).

    fewest-checks       Plan around demo 00's three obstacles with as few collision checks as possible.
    shortest-path       Same run, scored by joint-space path length.
    fastest-trajectory  Time a fixed 6-joint path as fast as possible within velocity and acceleration
                        limits, without straying more than 0.01 rad from it.
"""

import time

import numpy as np

from core.collision_manager import Box, ShapeCollisionManager, Sphere
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace

# --- Scene for the planning challenges: the same obstacles as demos/00_start_here.py ------

Q_START = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
Q_GOAL = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
OBSTACLES = [
    Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])),
    Box(np.array([0.15, 0.38, 0.38]), np.array([0.06, 0.08, 0.55])),
    Sphere(np.array([0.3, 0.3, 0.42]), 0.07),
]
VERIFY_STEP = 0.02  # rad: every returned edge is re-checked this finely (uncounted)

# --- Path and limits for the timing challenge ---------------------------------------------

# Twelve samples of a smooth curve, like smooth_path's output: stopping at each one is a waste.
_S = np.linspace(0.0, 1.0, 12)
TIMING_PATH = np.column_stack([
    1.6 * _S, 0.4 * np.sin(np.pi * _S), 1.0 * _S**2, -0.6 * _S, 0.2 * np.sin(2 * np.pi * _S), 0.2 * _S,
])
V_MAX = np.full(6, 1.0)  # rad/s
A_MAX = np.full(6, 2.0)  # rad/s^2
MAX_DEVIATION = 0.012    # rad from the path (0.01 + a little sampling slack)
LIMIT_SLACK = 1.05       # finite differences of sampled motion are noisy: allow 5%


class CountingStateSpace:
    """Wraps the real state space and counts every is_valid() call: one call = one collision check."""

    def __init__(self, space):
        self._space = space
        self.checks = 0

    def is_valid(self, q):
        self.checks += 1
        return self._space.is_valid(q)

    def __getattr__(self, name):
        return getattr(self._space, name)


def planning_scene():
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, OBSTACLES))
    return robot, JointStateSpace(robot)


def score_planner(plan):
    """Run plan(state_space, q_start, q_goal) once; return (problem or None, checks, length, seconds)."""
    robot, space = planning_scene()
    counting = CountingStateSpace(space)
    t0 = time.perf_counter()
    path = plan(counting, Q_START.copy(), Q_GOAL.copy())
    seconds = time.perf_counter() - t0
    if path is None or len(path) < 2:
        return "no path returned", counting.checks, None, seconds
    path = [np.asarray(q, dtype=float) for q in path]
    if not (np.allclose(path[0], Q_START) and np.allclose(path[-1], Q_GOAL)):
        return "path must start at Q_START and end at Q_GOAL", counting.checks, None, seconds
    for a, b in zip(path, path[1:]):
        steps = max(1, int(np.ceil(np.linalg.norm(b - a) / VERIFY_STEP)))
        for s in np.linspace(0.0, 1.0, steps + 1):
            q = a + s * (b - a)
            if not space.within_limits(q) or robot.in_collision(q):
                return f"edge passes through an obstacle or a joint limit near {np.round(q, 2)}", \
                    counting.checks, None, seconds
    length = float(sum(np.linalg.norm(b - a) for a, b in zip(path, path[1:])))
    return None, counting.checks, length, seconds


def _distance_to_path(q, path):
    best = np.inf
    for a, b in zip(path, path[1:]):
        u = np.clip(np.dot(q - a, b - a) / np.dot(b - a, b - a), 0.0, 1.0)
        best = min(best, float(np.linalg.norm(q - (a + u * (b - a)))))
    return best


def score_timing(time_path):
    """Run time_path(path, v_max, a_max) -> (t, q); return (problem or None, duration)."""
    t, q = time_path(TIMING_PATH.copy(), V_MAX.copy(), A_MAX.copy())
    t, q = np.asarray(t, dtype=float), np.asarray(q, dtype=float)
    if q.ndim != 2 or q.shape[1] != 6 or len(t) != len(q) or len(t) < 3:
        return "return (t, q) with t of shape (N,) and q of shape (N, 6)", None
    if np.any(np.diff(t) <= 0):
        return "time stamps must strictly increase", None
    if not (np.allclose(q[0], TIMING_PATH[0]) and np.allclose(q[-1], TIMING_PATH[-1])):
        return "trajectory must start and end at the path's ends", None
    worst = max(_distance_to_path(p, TIMING_PATH) for p in q)
    if worst > MAX_DEVIATION:
        return f"strays {worst:.3f} rad from the path (max {MAX_DEVIATION})", None
    dt = np.diff(t)
    velocity = np.diff(q, axis=0) / dt[:, None]
    acceleration = np.diff(velocity, axis=0) / ((dt[:-1] + dt[1:]) / 2)[:, None]
    if np.any(np.abs(velocity) > V_MAX * LIMIT_SLACK):
        return f"velocity reaches {np.abs(velocity).max():.2f} rad/s (limit {V_MAX[0]})", None
    if np.any(np.abs(acceleration) > A_MAX * LIMIT_SLACK):
        return f"acceleration reaches {np.abs(acceleration).max():.2f} rad/s^2 (limit {A_MAX[0]})", None
    return None, float(t[-1])
