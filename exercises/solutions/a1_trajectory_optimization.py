"""Reference solution for exercises/a1_trajectory_optimization.py."""

import numpy as np


def obstacle_cost(clearance, epsilon):
    c = np.asarray(clearance, dtype=float)
    cost = np.where(c < 0.0, epsilon / 2.0 - c, np.where(c < epsilon, (c - epsilon) ** 2 / (2.0 * epsilon), 0.0))
    slope = np.where(c < 0.0, -1.0, np.where(c < epsilon, (c - epsilon) / epsilon, 0.0))
    return cost, slope
