"""Checks for the capstone's helpers in exercises/my_capstone.py (python -m exercises capstone runs them)."""

import numpy as np
import pytest

from exercises import capstone, load
from exercises.solutions import (
    my_capstone as reference,  # only for expected values (the grasp, the right branch)
)

ex = load("my_capstone")


@pytest.fixture(scope="module")
def scene():
    return capstone.make_scene(capstone.PUBLIC_SEED)


@pytest.fixture(scope="module")
def grasp(scene):
    """The reference's grasp configuration for the cup on the shelf."""
    q, _ = reference.choose_grasp(scene, scene.cup_pick, scene.R_pick, [1.0, 0.0, 0.0])
    return q


def _closest_ik(scene, p, R, near):
    return min(scene.ik.inverse_kinematics(scene.pose(p, R)), key=lambda q: np.linalg.norm(q - near))


def test_cup_collides_at_and_below_the_grasp(scene, grasp):
    assert not ex.cup_collides(scene, grasp), (
        "At the grasp the cup stands 5 mm above the board, so it must NOT collide. "
        "Is your capsule too long? Its axis runs +-(cup_height/2 - cup_radius) along the tool's z axis."
    )
    sunk = _closest_ik(scene, scene.cup_pick - [0.0, 0.0, 0.01], scene.R_pick, grasp)
    assert ex.cup_collides(scene, sunk), (
        "With the tool 1 cm lower, the cup is 5 mm into the shelf's board: that must collide. "
        "Use the tool's z axis (fk(q)[:3, 2]) through the tool point (fk(q)[:3, 3]), and compare against cup_radius."
    )


def test_cup_collides_agrees_with_the_referee(scene):
    lo, hi = scene.robot.joint_limits()
    rng = np.random.default_rng(7)
    for q in rng.uniform(lo, hi, size=(300, 6)):
        clearance = capstone.cup_clearance(scene.robot, scene.shapes, q)
        if abs(clearance) < 0.003:
            continue                                  # too close to call: models may differ by a few millimetres
        assert ex.cup_collides(scene, q) == (clearance < 0), (
            f"At q = {np.round(q, 2).tolist()} the cup is {abs(clearance) * 1000:.0f} mm "
            f"{'inside' if clearance < 0 else 'clear of'} the nearest shape, but cup_collides says "
            f"{ex.cup_collides(scene, q)}. Check every shape in scene.shapes, not just the shelf."
        )


def test_straight_line_follows_the_line(scene, grasp):
    p_from, p_to = scene.cup_pick, scene.cup_pick - [scene.approach, 0.0, 0.0]
    path = ex.straight_line(scene, grasp, p_from, p_to, scene.R_pick)
    assert path is not None, "Backing straight out of the shelf from the grasp must work: did you return None?"
    path = [np.asarray(q, float) for q in path]
    assert np.allclose(path[0], grasp), "The path must start at q_from itself."
    d = (p_to - p_from) / np.linalg.norm(p_to - p_from)
    for q in path:
        T = scene.robot.fk(q)
        off = T[:3, 3] - p_from
        assert np.linalg.norm(off - (off @ d) * d) < 1e-3, "The tool left the straight line: solve IK for every step."
        assert np.allclose(T[:3, :3], scene.R_pick, atol=1e-6), "The tool must keep the orientation R all the way."
    assert np.linalg.norm(scene.robot.fk(path[-1])[:3, 3] - p_to) < 1e-3, "The path must end at p_to."
    jumps = [np.abs(b - a).max() for a, b in zip(path, path[1:])]
    assert max(jumps) <= 0.05 + 1e-9, (
        f"A step moves a joint {max(jumps):.2f} rad: pick the IK solution CLOSEST to the previous q, "
        "so the arm stays on one branch."
    )
    assert len(path) >= 24, f"Only {len(path)} configurations for 12 cm: solve IK every `step` (5 mm) along the line."


def test_straight_line_survives_the_pi_wrap(scene, grasp, monkeypatch):
    """At the grasp the wrist is at -pi, where IK may just as well report +pi: the same angle. straight_line must not
    mistake that for a 2 pi jump."""
    ik, calls = scene.ik.inverse_kinematics, []

    def wrapped(T):                                   # every other call: the same poses, the wrist written as +pi
        calls.append(T)
        solutions = [np.array(s, dtype=float) for s in ik(T)]
        for s in solutions:
            if len(calls) % 2 and s[5] < -3.0:
                s[5] += 2 * np.pi
        return solutions

    monkeypatch.setattr(scene.ik, "inverse_kinematics", wrapped)
    path = ex.straight_line(scene, grasp, scene.cup_pick, scene.cup_pick - [scene.approach, 0.0, 0.0], scene.R_pick)
    assert path is not None, (
        "IK wrote the wrist as +pi instead of -pi, and the line was refused as a jump. Shift each IK solution by "
        "whole turns towards the previous q first: s + 2*np.pi*np.round((q_prev - s) / (2*np.pi))."
    )
    assert max(np.abs(np.asarray(b) - np.asarray(a)).max() for a, b in zip(path, path[1:])) <= 0.05 + 1e-9


def test_straight_line_says_none_when_blocked(scene, grasp):
    into_panel = ex.straight_line(scene, grasp, scene.cup_pick, scene.cup_pick + [0.2, 0.0, 0.0], scene.R_pick)
    assert into_panel is None, "Driving 20 cm further into the shelf hits its back panel: return None."
    down = scene.cup_pick - [0.0, 0.0, 0.015]
    assert ex.straight_line(scene, grasp, scene.cup_pick, down, scene.R_pick) is not None, (
        "Lowering the empty gripper 1.5 cm is fine for the arm: with holding=False, ignore the cup."
    )
    assert ex.straight_line(scene, grasp, scene.cup_pick, down, scene.R_pick, holding=True) is None, (
        "Lowering 1.5 cm WITH the cup pushes it into the board: with holding=True, check cup_collides too."
    )


@pytest.mark.parametrize("where", ["pick", "place"])
def test_choose_grasp_picks_the_branch_nearest_home(scene, where):
    p, R, direction = ((scene.cup_pick, scene.R_pick, [1.0, 0.0, 0.0]) if where == "pick"
                       else (scene.cup_place, scene.R_place, [0.0, 1.0, 0.0]))
    got = ex.choose_grasp(scene, p, R, direction)
    want_q, _ = reference.choose_grasp(scene, p, R, direction)
    assert got is not None, f"The {where} pose has feasible IK branches: choose_grasp returned None."
    q, approach = got[0], [np.asarray(x, float) for x in got[1]]
    assert np.allclose(approach[-1], q), "The approach must END at the grasp configuration (pre-grasp first)."
    pre = np.asarray(p) - np.asarray(direction) * scene.approach
    assert np.linalg.norm(scene.robot.fk(approach[0])[:3, 3] - pre) < 1e-3, (
        "The approach must START at the pre-grasp point, scene.approach metres back along approach_dir."
    )
    assert np.allclose(q, want_q, atol=1e-6), (
        f"Branch {np.round(q, 2).tolist()} works, but another feasible branch has its pre-grasp closer to HOME. "
        "Try all 8, and measure from the pre-grasp (the approach's first q), not the grasp."
    )


def test_choose_grasp_unreachable(scene):
    assert ex.choose_grasp(scene, np.array([2.0, 0.0, 0.5]), scene.R_pick, [1.0, 0.0, 0.0]) is None, (
        "2 m away is out of the UR5's reach: no IK branch, so return None."
    )
