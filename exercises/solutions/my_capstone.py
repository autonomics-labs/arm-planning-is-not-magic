"""Reference entry for the capstone. Try the capstone yourself first: see exercises/my_capstone.py."""

import numpy as np

from exercises import capstone


def cup_collides(scene, q):
    """ch04, extended: the held cup is part of the robot. Model it as a capsule along the tool's z axis."""
    T = scene.robot.fk(q)
    half = scene.cup_height / 2 - scene.cup_radius
    axis = T[:3, 3] + np.outer(np.linspace(-half, half, 9), T[:3, 2])
    return any(float(shape.distance_to_points(axis).min()) <= scene.cup_radius for shape in scene.shapes)


def straight_line(scene, q_from, p_from, p_to, R, holding=False, step=0.005, max_jump=0.05):
    """ch03 + ch04: exact IK every 5 mm along a straight tool path, staying on q_from's branch."""
    lo, hi = scene.robot.joint_limits()
    n = max(1, int(np.ceil(np.linalg.norm(np.subtract(p_to, p_from)) / step)))
    path, q_prev = [np.asarray(q_from, float)], np.asarray(q_from, float)
    for i in range(1, n + 1):
        p = np.asarray(p_from) + (np.asarray(p_to) - np.asarray(p_from)) * i / n
        # IK returns angles in (-pi, pi]. Shift each solution by whole turns towards the previous q, or a joint
        # crossing +-pi (the wrist sits at -pi at both grasps) looks like a 2 pi jump and the line is refused.
        solutions = [s + 2 * np.pi * np.round((q_prev - s) / (2 * np.pi))
                     for s in scene.ik.inverse_kinematics(scene.pose(p, R))]
        solutions = [s for s in solutions if np.all(s >= lo) and np.all(s <= hi)]
        if not solutions:
            return None
        q = min(solutions, key=lambda s: np.linalg.norm(s - q_prev))
        if np.abs(q - q_prev).max() > max_jump:               # the nearest solution is on another branch
            return None
        if not scene.space.is_valid(q) or (holding and cup_collides(scene, q)):
            return None
        path.append(q)
        q_prev = q
    return path


def choose_grasp(scene, p, R, approach_dir):
    """ch03: try every IK branch for the grasp; keep those with a clear straight approach; take the one whose
    pre-grasp is closest to HOME. Returns (q_grasp, [pre-grasp, ..., grasp]) or None."""
    lo, hi = scene.robot.joint_limits()
    best = None
    for q in scene.ik.inverse_kinematics(scene.pose(p, R)):
        if not (np.all(q >= lo) and np.all(q <= hi)) or not scene.space.is_valid(q):
            continue
        line = straight_line(scene, q, p, np.asarray(p) - np.asarray(approach_dir) * scene.approach, R)
        if line is None:
            continue
        cost = float(np.linalg.norm(line[-1] - scene.home))
        if best is None or cost < best[0]:
            best = (cost, q, line[::-1])
    return None if best is None else (best[1], best[2])


def plan_free(scene, q_a, q_b, holding, seed):
    """ch05 + ch06, given: RRT-Connect, then shortcut and smooth, with the cup checked while it is held."""
    return capstone.plan_free(scene, q_a, q_b, holding, seed, cup_collides)


def pick_and_place(scene):
    """HOME -> pre-grasp -> approach -> close -> lift -> retreat -> transfer -> place -> open -> withdraw."""
    up = np.array([0.0, 0.0, scene.lift])
    pick = choose_grasp(scene, scene.cup_pick, scene.R_pick, [1.0, 0.0, 0.0])
    place = choose_grasp(scene, scene.cup_place, scene.R_place, [0.0, 1.0, 0.0])
    if pick is None or place is None:
        raise RuntimeError("no IK branch has a clear straight approach")
    q_pick, approach = pick
    q_place, lower = place
    lift = straight_line(scene, q_pick, scene.cup_pick, scene.cup_pick + up, scene.R_pick, holding=True)
    out = scene.cup_pick + up - [scene.approach, 0.0, 0.0]
    retreat = lift and straight_line(scene, lift[-1], scene.cup_pick + up, out, scene.R_pick, holding=True)
    withdraw = straight_line(scene, q_place, scene.cup_place, scene.cup_place - [0.0, scene.approach, 0.0],
                             scene.R_place)
    if not (lift and retreat and withdraw):
        raise RuntimeError("a straight lift, retreat or withdraw is blocked")
    return [
        ("home -> pre-grasp", plan_free(scene, scene.home, approach[0], holding=False, seed=1), False),
        ("approach", approach, False),
        ("lift", lift, True),
        ("retreat", retreat, True),
        ("transfer", plan_free(scene, retreat[-1], lower[0], holding=True, seed=2), True),
        ("place", lower, True),
        ("withdraw", withdraw, False),
    ]
