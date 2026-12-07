"""Checks for exercises/ch11_constrained_motion.py"""

import numpy as np

from exercises import load

ex = load("11")

# A flat constraint (the line y = 0) and a curved one (the unit circle), sampled at 10 points.
LINE = [np.array([x, 0.0]) for x in np.linspace(0, 1, 10)]
ARC = [np.array([np.cos(a), np.sin(a)]) for a in np.linspace(0, np.pi / 2, 10)]


def on_line(q):
    return np.array([q[1]])


def on_circle(q):
    return np.array([np.linalg.norm(q) - 1.0])


def test_a_straight_edge_stays_on_a_flat_constraint():
    assert ex.edge_on_manifold(LINE[0], LINE[-1], on_line, 1e-9), "Every point between two points of y = 0 has y = 0."


def test_a_long_chord_leaves_a_curved_constraint():
    assert not ex.edge_on_manifold(ARC[0], ARC[-1], on_circle, 1e-3), (
        "The chord across a quarter circle dips to about 0.29 below it: check the points BETWEEN the ends, "
        "not just the ends (they are on the circle).")
    assert ex.edge_on_manifold(ARC[0], ARC[1], on_circle, 1e-2), "A short chord stays within 1 cm of the circle."


def test_a_flat_constraint_shortcuts_to_start_and_goal():
    result = ex.shortcut_on_manifold(LINE, on_line, 1e-9)
    assert len(result) == 2, "On a flat constraint every edge is allowed, so start -> goal is enough."


def test_a_curved_constraint_keeps_every_edge_within_tolerance():
    # 2 cm tolerance: a chord over two arc steps sags 1.5 cm (allowed), over three steps 3.4 cm (not allowed).
    result = ex.shortcut_on_manifold(ARC, on_circle, 2e-2)
    for qa, qb in zip(result, result[1:]):
        assert ex.edge_on_manifold(qa, qb, on_circle, 2e-2), f"The edge {qa} -> {qb} leaves the circle."
    assert 2 < len(result) < len(ARC), "Some waypoints can go (short chords stay close), but not all of them."
    indices = [next(i for i, p in enumerate(ARC) if np.array_equal(p, q)) for q in result]
    assert indices == sorted(indices) and indices[0] == 0 and indices[-1] == len(ARC) - 1, (
        "Keep the start and the goal, and keep the original waypoints in order.")


def test_a_ur5_straight_line_path_stays_on_its_line():
    from core.cartesian import cartesian_line
    from core.robot_model import UR5RobotModel

    robot = UR5RobotModel()
    line = cartesian_line(robot, [0.45, 0.20, 0.25], [0.45, -0.20, 0.25], [0.0, -1.2, 1.4, -1.77, -1.57, 0.0])

    def error(q):                                    # the tool on the line x = 0.45, z = 0.25, and upright
        pose = robot.fk(q)
        return np.array([pose[0, 3] - 0.45, pose[2, 3] - 0.25, pose[0, 2], pose[1, 2]])

    path = list(line.path)
    assert not ex.edge_on_manifold(path[0], path[-1], error, 1e-3), (
        "A straight JOINT-space edge between the line's two ends only turns the base: the tool swings along an "
        "arc about 5 cm off the line. edge_on_manifold must catch that.")
    result = ex.shortcut_on_manifold(path, error, 1e-3)
    assert len(result) < len(path), "Neighbouring states are close, so some waypoints can still go."
    for qa, qb in zip(result, result[1:]):
        assert ex.edge_on_manifold(qa, qb, error, 1e-3), "Every kept edge must keep the tool within 1 mm of the line."
