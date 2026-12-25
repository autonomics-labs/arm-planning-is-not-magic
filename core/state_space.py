"""
State space abstraction (Configuration Space).

This module defines how joint-space states are:
- Sampled
- Validated
- Interpolated

This mirrors how OMPL thinks about state spaces, but remains
library-agnostic and explicit for learning purposes.
"""

import math
from typing import Optional

import numpy as np

from core.robot_model import RobotModel


class JointStateSpace:
    """
    Joint-space (C-space) for an n-DOF robot.

    This class intentionally:
    - Knows NOTHING about planning algorithms
    - Knows NOTHING about timing or dynamics
    - Only reasons about valid configurations
    """

    batch_edges = False   # set True to let the scratch planners check each edge's samples in one batch (chapter 15)

    def __init__(self, robot_model: RobotModel):
        """Initialize the joint state space."""
        self.robot = robot_model
        self.dim = robot_model.dof()
        self.lower, self.upper = robot_model.joint_limits()
        self._lower_t = tuple(float(v) for v in self.lower)
        self._upper_t = tuple(float(v) for v in self.upper)

    # ------------------------------------------------------------------
    # Sampling
    # ------------------------------------------------------------------

    def sample_uniform(self, rng: Optional[np.random.Generator] = None) -> np.ndarray:
        """Uniform random sample in joint limits, from `rng`, or NumPy's global random state when it is None."""
        # Exercise hook (doc 01): clamp or bias `lower` / `upper` here to see how
        # C-space sampling restrictions affect from-scratch planners.
        lower, upper = self.lower, self.upper
        if rng is None:
            return np.random.uniform(lower, upper)
        return rng.uniform(lower, upper)

    # ------------------------------------------------------------------
    # Validity
    # ------------------------------------------------------------------

    def within_limits(self, q: np.ndarray) -> bool:
        """Check joint limits only (no collision). ``q`` must hold one value per joint.

        Raises:
            ValueError: if ``q`` isn't a sequence of ``dim`` values. (It used to fall back to NumPy broadcasting, so a
                single value, ``[0.0]``, was compared with every joint's limits and passed.)
        """
        vals = q.tolist() if isinstance(q, np.ndarray) else q
        try:
            n = len(vals)
        except TypeError:
            n = None
        if n != self.dim:
            raise ValueError(f"within_limits needs {self.dim} joint values (one per joint), got {np.shape(q) or 'a scalar'}")
        for v, lo, hi in zip(vals, self._lower_t, self._upper_t):
            if not (lo <= v <= hi):
                return False
        return True

    def is_valid(self, q: np.ndarray) -> bool:
        """Full state validity check."""
        if not self.within_limits(q):
            return False
        return not self.robot.in_collision(q)

    def is_valid_batch(self, Q: np.ndarray) -> np.ndarray:
        """``is_valid`` for a (B, dim) batch: a (B,) bool array (chapter 15). Uses the collision manager's
        ``in_collision_batch`` when it has one, else loops over ``robot.in_collision``."""
        Q = np.asarray(Q, dtype=float)
        ok = ((Q >= self.lower) & (Q <= self.upper)).all(axis=1)
        manager = getattr(self.robot, "_collision_manager", None)
        if hasattr(manager, "in_collision_batch"):
            ok[ok] = ~manager.in_collision_batch(Q[ok])
        else:
            ok[ok] = [not self.robot.in_collision(q) for q in Q[ok]]
        return ok

    # ------------------------------------------------------------------
    # Distance & Interpolation
    # ------------------------------------------------------------------

    def distance(self, q1: np.ndarray, q2: np.ndarray) -> np.floating:
        """Compute the distance between two joint configurations."""
        return self.robot.distance(q1, q2)

    def interpolate(self, q1: np.ndarray, q2: np.ndarray, alpha: float) -> np.ndarray:
        """
        Linear interpolation in joint space.

        alpha in [0, 1]
        """
        return (1.0 - alpha) * q1 + alpha * q2

    def discretize(self, q1: np.ndarray, q2: np.ndarray, step_size: float):
        """
        Discretize a segment for collision checking.

        Args:
            q1, q2: endpoints
            step_size: max joint-space distance between samples
        """
        dist = self.distance(q1, q2)
        if dist == 0:
            return [q1]

        steps = int(math.ceil(dist / step_size))
        alphas = np.linspace(0.0, 1.0, steps + 1)[:, None]
        return list(q1 + alphas * (q2 - q1))
