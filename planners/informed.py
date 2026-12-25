"""Informed RRT* (chapter 13): once a path of cost ``c_best`` exists, sample only where a shorter one can be.

A path through a point ``x`` has length at least ``|q_start - x| + |x - q_goal|``. So every point of a path shorter
than ``c_best`` lies in the ellipsoid ``{x : |q_start - x| + |x - q_goal| <= c_best}``: a prolate hyperspheroid
with the start and the goal as its foci. Samples outside it can never help (Gammell, Srinivasa, Barfoot 2014).
"""

from math import gamma, pi
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from planners.scratch import rrt_star

_TRIES = 100  # box-clipping retries before falling back to a uniform sample


def _unit_ball_sample(n: int, rng: np.random.Generator) -> np.ndarray:
    """A uniform point in the unit n-ball: a random direction, at radius U**(1/n)."""
    x = rng.standard_normal(n)
    return x * (rng.random() ** (1.0 / n) / np.linalg.norm(x))


def _rotation_to_axis(axis: np.ndarray) -> np.ndarray:
    """An orthogonal matrix that sends the first basis vector to the unit vector ``axis`` (a Householder reflection)."""
    n = len(axis)
    e1 = np.zeros(n)
    e1[0] = 1.0
    v = e1 - axis
    if v @ v < 1e-18:
        return np.eye(n)
    return np.eye(n) - 2.0 * np.outer(v, v) / (v @ v)


def informed_sample(
    q_start: np.ndarray, q_goal: np.ndarray, c_best: float, rng: np.random.Generator
) -> np.ndarray:
    """One point drawn uniformly from ``{x : |x - q_start| + |x - q_goal| <= c_best}``."""
    n = len(q_start)
    c_min = float(np.linalg.norm(q_goal - q_start))
    c_best = max(float(c_best), c_min)
    if c_min < 1e-12:  # start == goal: the ellipsoid is a ball of diameter c_best around them
        return q_start + (c_best / 2.0) * _unit_ball_sample(n, rng)
    radii = np.full(n, np.sqrt(c_best**2 - c_min**2) / 2.0)  # across the start-goal line
    radii[0] = c_best / 2.0  # along it
    rotation = _rotation_to_axis((q_goal - q_start) / c_min)
    return (q_start + q_goal) / 2.0 + rotation @ (radii * _unit_ball_sample(n, rng))


def ellipsoid_volume_ratio(
    q_start: np.ndarray, q_goal: np.ndarray, c_best: float, lower: np.ndarray, upper: np.ndarray
) -> float:
    """The ellipsoid's volume divided by the box's: the share of uniform samples that are still useful.

    The ellipsoid is not clipped to the box, so the ratio is an upper bound when it sticks out.
    """
    n = len(q_start)
    c_min = float(np.linalg.norm(q_goal - q_start))
    c_best = max(float(c_best), c_min)
    unit_ball = pi ** (n / 2.0) / gamma(n / 2.0 + 1.0)
    volume = unit_ball * (c_best / 2.0) * (np.sqrt(c_best**2 - c_min**2) / 2.0) ** (n - 1)
    return float(volume / np.prod(np.asarray(upper) - np.asarray(lower)))


def informed_rrt_star(
    state_space, q_start: np.ndarray, q_goal: np.ndarray, **kwargs: Any
) -> Tuple[Optional[List[np.ndarray]], Dict[str, Any]]:
    """``rrt_star`` that keeps improving: anytime, and informed sampling after the first path.

    Takes ``rrt_star``'s keywords. ``stats["history"]`` is the cost-vs-effort curve. Pass ``informed=False`` to
    keep the loop going with uniform samples instead, so the sampler is the only difference between two runs.
    """
    informed = kwargs.pop("informed", True)
    lower, upper = np.asarray(state_space.lower), np.asarray(state_space.upper)

    def sampler(rng: np.random.Generator, c_best: float) -> np.ndarray:
        for _ in range(_TRIES):
            q = informed_sample(q_start, q_goal, c_best, rng)
            if np.all(q >= lower) and np.all(q <= upper):  # the ellipsoid may stick out of the joint limits
                return q
        return state_space.sample_uniform(rng)

    kwargs.setdefault("anytime", True)
    return rrt_star(state_space, q_start, q_goal, sampler=sampler if informed else None, **kwargs)
