"""The capstone's referee (exercises/capstone.py): par, determinism, every rejection rule, and the counting."""

import importlib
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from exercises import capstone
from exercises.challenges import seed_global_rngs
from exercises.solutions import my_capstone as reference

REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def segments():
    """The reference entry's segments on the public scene, planned exactly as the scorer plans them."""
    seed_global_rngs(capstone.PUBLIC_SEED)
    return reference.pick_and_place(capstone.make_scene(capstone.PUBLIC_SEED))


def _replace(segments, name, path=None, holding=None):
    return [(n, path if n == name and path is not None else p, holding if n == name and holding is not None else h)
            for n, p, h in segments]


def test_par_on_the_public_scene_is_deterministic():
    first, second = capstone.run(reference.pick_and_place), capstone.run(reference.pick_and_place)
    assert first == second
    assert first["problem"] is None
    # Measured on the #86 geometry (macOS arm64; Linux can differ by a check or two, see exercises/challenges.py).
    assert first["duration"] == pytest.approx(11.0, abs=0.05)
    assert 1950 <= first["checks"] <= 2050
    assert first["tracking"] < 0.05                  # degrees: the ch10 controller tracks the plan closely
    assert first["tilt"] > 90                        # par spills the cup: the no-spill badge is the learner's to win


def test_a_better_entry_beats_par_and_keeps_the_cup_upright():
    """The badge can be earned with course tools: a straight, upright transfer (yaw turning 90 degrees on the way)."""

    def rz(angle):
        c, s = np.cos(angle), np.sin(angle)
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    def upright_line(scene, q_from, p_from, p_to, step=0.005):
        lo, hi = scene.robot.joint_limits()
        n = int(np.ceil(np.linalg.norm(p_to - p_from) / step))
        path = [q_from]
        for i in range(1, n + 1):
            T = scene.pose(p_from + (p_to - p_from) * i / n, rz(np.pi / 2 * i / n))
            q = min((s for s in scene.ik.inverse_kinematics(T) if np.all(s >= lo) and np.all(s <= hi)),
                    key=lambda s: np.linalg.norm(s - path[-1]))
            assert np.abs(q - path[-1]).max() < 0.05 and scene.space.is_valid(q)
            assert not reference.cup_collides(scene, q)
            path.append(q)
        return path

    def pick_and_place(scene):
        up = np.array([0.0, 0.0, scene.lift])
        q_pick, approach = reference.choose_grasp(scene, scene.cup_pick, scene.R_pick, [1.0, 0.0, 0.0])
        lift = reference.straight_line(scene, q_pick, scene.cup_pick, scene.cup_pick + up, scene.R_pick, True)
        out = scene.cup_pick + up - [scene.approach, 0.0, 0.0]
        retreat = reference.straight_line(scene, lift[-1], scene.cup_pick + up, out, scene.R_pick, True)
        above = scene.cup_place - [0.0, scene.approach, 0.0]
        transfer = upright_line(scene, retreat[-1], out, above)
        place = reference.straight_line(scene, transfer[-1], above, scene.cup_place, scene.R_place, True)
        return [("home -> pre-grasp", reference.plan_free(scene, scene.home, approach[0], False, 1), False),
                ("approach", approach, False), ("lift", lift, True), ("retreat", retreat, True),
                ("transfer", transfer, True), ("place", place, True), ("withdraw", place[::-1], False)]

    better, par = capstone.run(pick_and_place, seed=1), capstone.run(reference.pick_and_place, seed=1)
    assert better["problem"] is None and par["problem"] is None
    assert better["duration"] < par["duration"] and better["checks"] < par["checks"]
    assert better["tilt"] < 0.1 <= capstone.NO_SPILL_DEG < par["tilt"]


def test_variants_move_the_cup_and_its_place():
    public, variant = capstone.make_scene(0), capstone.make_scene(1)
    assert np.allclose(public.cup_pick, [0.62, 0.0, 0.375]) and np.allclose(public.cup_place, [0.0, 0.60, 0.265])
    assert not np.allclose(public.cup_pick, variant.cup_pick) and not np.allclose(public.cup_place, variant.cup_place)
    assert abs(variant.cup_pick[1]) <= 0.06 and abs(variant.cup_place[0]) <= 0.05


def test_the_public_scene_is_sane():
    scene = capstone.make_scene()
    assert scene.space.is_valid(scene.home), "HOME must be collision-free (it touched the top board before #86)"
    q, _ = reference.choose_grasp(scene, scene.cup_pick, scene.R_pick, [1.0, 0.0, 0.0])
    assert capstone.cup_clearance(scene.robot, scene.shapes, q) == pytest.approx(capstone.GAP, abs=1e-9)
    feasible = [s for s in scene.ik.inverse_kinematics(scene.pose(scene.cup_pick, scene.R_pick))
                if scene.space.is_valid(s)]
    assert 1 < len(feasible) < 8, "goal selection should matter: some branches work, some don't"


def test_valid_reference_segments(segments):
    assert capstone.referee(segments)["problem"] is None


@pytest.mark.parametrize("break_it, problem", [
    (lambda s: [(s[0][0], [s[0][1][0] + 0.1] + s[0][1][1:], False)] + s[1:], "must start at HOME"),
    (lambda s: [s[0], (s[1][0], s[1][1][1:], False)] + s[2:], "must join up"),
    (lambda s: [(n, p, False) for n, p, _ in s], "never picked up"),
    (lambda s: [(n, p, True) for n, p, _ in s], "start and end with the gripper open"),
    (lambda s: _replace(s, "retreat", holding=False), "dropped in mid-air"),
    (lambda s: _replace(s, "transfer", path=[s[4][1][0], s[4][1][-1]]), "collision or joint limit"),
    (lambda s: "not segments", "list of (name, joint_path, holding)"),
    (lambda s: [], "no segments"),
    (lambda s: [("a", [[0.0, 1.0]], False)], "6 finite joint angles"),
])
def test_referee_rejects(segments, break_it, problem):
    result = capstone.referee(break_it(segments))
    assert result["problem"] is not None and problem in result["problem"], result["problem"]
    assert result["duration"] is None


def test_referee_counts_the_held_cup(segments):
    """The held cup is part of the robot: here the arm is clear, but the cup goes 1.5 cm into the side table."""
    scene = capstone.make_scene()
    q_place = segments[5][1][-1]
    lowered = [s + 2 * np.pi * np.round((q_place - s) / (2 * np.pi))
               for s in scene.ik.inverse_kinematics(scene.pose(scene.cup_place - [0.0, 0.0, 0.015], capstone.R_PLACE))]
    q_low = min(lowered, key=lambda s: np.linalg.norm(s - q_place))
    assert scene.space.is_valid(q_low) and capstone.cup_clearance(scene.robot, scene.shapes, q_low) < -0.005
    place = segments[5][1]
    problem = capstone.referee(_replace(segments, "place", path=place[:-1] + [q_low, place[-1]]))["problem"]
    assert problem is not None and "the cup counts" in problem, problem


def test_referee_checks_the_grasp_against_its_own_scene(segments):
    assert "not at the cup" in capstone.referee(segments, seed=1)["problem"]


def test_referee_checks_the_place_pose(segments):
    lowered = [q.copy() for q in segments[5][1]]
    lowered[-1] = lowered[-1] + [0.0, 0.0, 0.0, 0.0, 0.0, 0.02]        # the last joint turns the cup 1.1 degrees
    broken = _replace(segments, "place", path=lowered)
    broken = _replace(broken, "withdraw", path=[lowered[-1]] + segments[6][1][1:])
    assert "not at its place" in capstone.referee(broken)["problem"]


def test_referee_checks_the_tracked_motion(segments, monkeypatch):
    demo10 = importlib.import_module("demos.10_tracking_controller")
    bad = np.array([0.0, 0.3, 0.0, 0.0, 0.0, 0.0])                      # the arm lying on the floor
    assert not capstone.make_scene().space.is_valid(bad)
    monkeypatch.setattr(demo10, "simulate", lambda q_cmd, *args, **kwargs: np.tile(bad, (len(q_cmd), 1)))
    assert "TRACKED motion collides" in capstone.referee(segments)["problem"]


def test_counting_includes_checks_made_through_the_robot(segments):
    def entry(scene):
        scene.robot.in_collision(scene.home)                            # straight to the robot, not via the space
        scene.space.is_valid(scene.home)
        return segments

    result = capstone.run(entry)
    assert result["problem"] is None and result["checks"] == 2


@pytest.mark.parametrize("error, problem", [(NotImplementedError("todo"), "not started yet: todo"),
                                            (ValueError("oops"), "pick_and_place raised ValueError: oops")])
def test_run_reports_an_entry_that_raises(error, problem):
    def entry(scene):
        raise error

    result = capstone.run(entry)
    assert result["problem"] == problem and result["checks"] is None


def test_cli_json_with_the_reference():
    env = {**os.environ, "PYTHONPATH": str(REPO_ROOT)}
    out = subprocess.run([sys.executable, "-m", "exercises", "capstone", "--solutions", "--json", "--scene-seed", "0"],
                         cwd=REPO_ROOT, env=env, capture_output=True, text=True, timeout=300)
    assert out.returncode == 0, out.stderr
    result = json.loads(out.stdout)
    assert result["format"] == "arm-planning-is-not-magic/challenge-result/1" and result["scene_seeds"] == [0]
    assert set(result["challenges"]) == {name for name, *_ in capstone.CAPSTONE}
    for name, row in result["challenges"].items():
        assert row["problem"] is None and row["score"] == row["par"], name


def test_cli_with_the_untouched_stub_says_waiting_and_fails():
    env = {k: v for k, v in os.environ.items() if k != "EXERCISES_SOLUTIONS"}
    env["PYTHONPATH"] = str(REPO_ROOT)
    out = subprocess.run([sys.executable, "-m", "exercises", "capstone", "--scene-seed", "0"],
                         cwd=REPO_ROOT, env=env, capture_output=True, text=True, timeout=300)
    assert out.returncode == 1
    assert "8 check(s) waiting" in out.stdout and "not started yet" in out.stdout


def test_the_arm_may_not_pass_through_the_cup_standing_or_held():
    """#96: the referee checked the cup only against the shelf and the table, and only while it was held. Now the
    arm's links up to wrist 2 must stay clear of it everywhere; the gripper may reach into it to grasp it."""
    scene = capstone.make_scene(0)
    robot = scene.robot
    on_shelf = capstone.standing_cups(scene)["shelf"]
    segments = reference.pick_and_place(scene)
    grasp = segments[[holding for *_, holding in segments].index(True)][1][0]
    assert not capstone.cup_hits_arm(robot, grasp, on_shelf)                         # gripper only: allowed
    through_standing = np.array([0.024, -1.063, 1.034, -0.599, 1.914, -4.002])
    assert scene.space.is_valid(through_standing) and capstone.cup_hits_arm(robot, through_standing, on_shelf)
    held_in_arm = np.array([-0.62, -0.69, 0.37, -0.66, 3.14, -3.14])               # accepted before the fix
    assert scene.space.is_valid(held_in_arm) and capstone.cup_clearance(robot, scene.shapes, held_in_arm) > 0
    assert capstone.cup_hits_arm(robot, held_in_arm, capstone.cup_axis(robot.fk(held_in_arm)))
