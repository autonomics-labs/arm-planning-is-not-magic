"""A sphere decomposition of the robot (docs/15_production_speed.md).

Production checkers such as VAMP do not measure the distance from a capsule's axis. They cover each link with a few
spheres: a sphere test is one subtraction, one dot product and one compare, with no branches, so a CPU does many
at once. This file builds that model from our capsules, to measure what it costs and what it gets wrong:

    k spheres per capsule, each with the capsule's radius, centred along its axis.

Those spheres sit *inside* the capsule, so the model can only be too optimistic: it may call a configuration free
when the capsule hits something (the gaps between spheres), and it never calls a free configuration colliding.
More spheres close the gaps and cost more. ``tests/test_sphere_model.py`` checks both facts.
"""

import numpy as np


def sphere_centres(starts: np.ndarray, ends: np.ndarray, k: int) -> np.ndarray:
    """Centres of ``k`` spheres along each capsule axis: (..., K, 3) starts and ends give (..., K, k, 3).

    The j-th centre is the midpoint of the j-th of k equal slices of the axis.
    """
    if k < 1:
        raise ValueError(f"need at least one sphere per capsule, got k={k}")
    t = (np.arange(k) + 0.5) / k
    return starts[..., None, :] + t[:, None] * (ends - starts)[..., None, :]


def sphere_in_collision_batch(manager, Q: np.ndarray, k: int) -> np.ndarray:
    """Which of the (B, dof) configurations ``Q`` collide, judged by k spheres per capsule: a (B,) bool array.

    ``manager`` is a ``ShapeCollisionManager``: its robot, radii, obstacles, floor and self-collision pairs define
    what is checked, so the only difference from ``manager.in_collision_batch`` is the model of the robot.

    The self-collision test builds a (B, pairs, k, k) array: keep B * k * k modest (B = 600 at k = 16 is fine).
    """
    Q = np.asarray(Q, dtype=float)
    starts, ends = manager.robot.capsule_segments_batch(Q)
    centres = sphere_centres(starts, ends, k)                               # (B, K, k, 3)
    radii = manager._radii[None, :, None]                                   # (1, K, 1): one radius per capsule
    hit = np.zeros(len(Q), dtype=bool)

    if manager.floor_z is not None and manager._floor_capsules:
        low = centres[..., 2][:, manager._floor_capsules] - radii[:, manager._floor_capsules]
        hit |= (low < manager.floor_z).any(axis=(1, 2))

    for shape in manager.shapes:                                            # sphere vs solid: distance <= radius
        hit |= (shape.distance_to_points(centres) <= radii).any(axis=(1, 2))

    if manager.self_collision and manager._all_self_pairs:
        pairs = np.asarray(manager._all_self_pairs)
        a, b = pairs[:, 0], pairs[:, 1]
        gap = np.linalg.norm(centres[:, a, :, None, :] - centres[:, b, None, :, :], axis=-1)   # (B, P, k, k)
        hit |= (gap <= (radii[:, a, :, None] + radii[:, b, None, :])).any(axis=(1, 2, 3))
    return hit
