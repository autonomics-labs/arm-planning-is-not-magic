"""Reference solution for exercises/ch14_optimization_planning.py."""

import numpy as np


def stomp_update(costs, noise, h=10.0):
    spread = costs.max(axis=0) - costs.min(axis=0)
    p = np.exp(-h * (costs - costs.min(axis=0)) / np.where(spread > 0.0, spread, 1.0))
    p /= p.sum(axis=0)
    return np.einsum("kt,ktj->tj", p, noise)
