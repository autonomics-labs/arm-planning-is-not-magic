"""Reference solution for exercises/ch11_constrained_motion.py."""

import numpy as np


def edge_on_manifold(qa, qb, error, tolerance, samples=20):
    qa, qb = np.asarray(qa, dtype=float), np.asarray(qb, dtype=float)
    return all(np.abs(error(qa + (qb - qa) * k / samples)).max() <= tolerance for k in range(samples + 1))


def shortcut_on_manifold(path, error, tolerance, samples=20):
    result, i = [path[0]], 0
    while i < len(path) - 1:
        j = next(j for j in range(len(path) - 1, i, -1)
                 if j == i + 1 or edge_on_manifold(path[i], path[j], error, tolerance, samples))
        result.append(path[j])
        i = j
    return result
