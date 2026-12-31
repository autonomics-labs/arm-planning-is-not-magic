"""REFERENCE challenge entries: they define "par" on the scoreboard. Can you beat them?"""

import numpy as np

from core.path_smoothing import shortcut_smoothing
from parameterization import ToppraTimeParameterizer
from planners import ScratchPlanner


def plan(state_space, q_start, q_goal):
    """Bidirectional RRT-Connect, then a few shortcut passes (each costs checks but saves length)."""
    path = ScratchPlanner(state_space, "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=30.0)
    if path is None:
        return None
    # shortcut_smoothing picks random pairs: give it a seeded generator for a repeatable score (RandomState(0) makes
    # the picks par was measured with; np.random.default_rng(0) works just as well in your own entry).
    return shortcut_smoothing(path, lambda q: not state_space.is_valid(q), max_iterations=10,
                              rng=np.random.RandomState(0))


def time_path(path, v_max, a_max):
    """TOPP-RA's default mode: one smooth curve within 0.01 rad of the path, no stops."""
    return ToppraTimeParameterizer(v_max, a_max, n_samples=400).compute(path)


def gentle_time_path(path, v_max, a_max, deadline):
    """Stretch the smooth timing by k to divide velocities by k and accelerations by k squared."""
    t, q = time_path(path, v_max, a_max)
    # Normalise first so the last time stamp lands exactly on the deadline.
    return t / t[-1] * deadline, q
