"""The challenge scorer: deterministic, machine-independent, and hard to game (a shared result must mean the same everywhere)."""

import json
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from exercises import challenges
from exercises.solutions import my_challenges as reference
from planners import ScratchPlanner

REPO = __import__("pathlib").Path(__file__).resolve().parents[1]


def _rrt_connect(space, q_start, q_goal):
    return ScratchPlanner(space, "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=30.0)


def test_the_same_entry_and_seeds_always_give_the_same_score():
    first = challenges.score(reference, seeds=(1, 2))
    second = challenges.score(reference, seeds=(1, 2))
    assert first == second
    assert all(result["problem"] is None for result in first.values())


def test_a_memorised_path_scores_zero_checks_on_the_public_scene_but_fails_every_variant():
    _, space, q_start, q_goal = challenges.planning_scene(challenges.PUBLIC_SEED)
    recorded = reference.plan(space, q_start, q_goal)

    def replay(space, q_start, q_goal):        # never calls the checker
        return [q.copy() for q in recorded]

    public = challenges.score_planner(replay, challenges.PUBLIC_SEED)
    assert public["problem"] is None and public["checks"] == 0      # why the score is never taken on seed 0
    entry = SimpleNamespace(plan=replay, time_path=reference.time_path, gentle_time_path=reference.gentle_time_path)
    result = challenges.score(entry, seeds=challenges.DEFAULT_SEEDS)["fewest-checks"]
    assert result["score"] is None and result["problem"].startswith("seed 1:")


def test_checks_are_counted_however_the_entry_reaches_the_checker():
    class Hidden:
        """The real state space, but every check goes straight to robot.in_collision."""

        def __init__(self, space):
            self._space = space

        def is_valid(self, q):
            return self._space.within_limits(q) and not self._space.robot.in_collision(q)

        def __getattr__(self, name):
            return getattr(self._space, name)

    honest = challenges.score_planner(_rrt_connect, seed=1)
    sneaky = challenges.score_planner(lambda s, a, b: _rrt_connect(Hidden(s), a, b), seed=1)
    assert honest["checks"] > 0
    assert sneaky["checks"] == honest["checks"]


def test_the_scorers_own_verification_is_not_counted():
    calls = []

    def counted_plan(space, q_start, q_goal):
        class Counting:
            def is_valid(self, q):
                calls.append(1)
                return space.is_valid(q)

            def __getattr__(self, name):
                return getattr(space, name)

        return _rrt_connect(Counting(), q_start, q_goal)

    assert challenges.score_planner(counted_plan, seed=2)["checks"] == len(calls) > 0


@pytest.mark.parametrize("seed", range(1, 11))
def test_every_scene_variant_is_reproducible_valid_and_needs_a_planner(seed):
    q_start, q_goal, obstacles = challenges.scene(seed)
    again = challenges.scene(seed)
    assert np.array_equal(q_goal, again[1])
    assert all(np.array_equal(a.center, b.center) for a, b in zip(obstacles, again[2]))
    robot, space, *_ = challenges.planning_scene(seed)
    assert space.is_valid(q_start) and space.is_valid(q_goal)
    assert challenges._blocked(robot, q_start, q_goal)
    assert not np.allclose(q_goal, challenges.Q_GOAL)


def test_the_reference_entry_is_valid_on_ten_variants():
    results = challenges.score(reference, seeds=tuple(range(1, 11)))
    assert all(result["problem"] is None for result in results.values()), results


def test_the_json_result_is_stable_and_has_no_wall_clock_time(tmp_path):
    entry = tmp_path / "entry.py"
    entry.write_text("# an entry\n")
    scores = challenges.score(reference, seeds=(1,))
    text = challenges.result_json(scores, scores, (1,), entry)
    assert text == challenges.result_json(scores, scores, (1,), entry)
    data = json.loads(text)
    assert data["format"] == challenges.RESULT_FORMAT
    assert data["scene_seeds"] == [1]
    assert set(data["challenges"]) == {"fewest-checks", "shortest-path", "fastest-trajectory", "gentlest-trajectory"}
    assert data["challenges"]["gentlest-trajectory"]["unit"] == "rad/s^2"
    for result in data["challenges"].values():
        assert set(result) == {"score", "per_seed", "problem", "unit", "par"}
    assert "seconds" not in text and "wall" not in text


def test_the_command_line_prints_json_a_learner_can_paste():
    run = subprocess.run([sys.executable, "-m", "exercises", "challenge", "--solutions", "--json", "--scene-seed", "1"],
                         cwd=REPO, capture_output=True, text=True, check=True)
    data = json.loads(run.stdout)
    for result in data["challenges"].values():
        assert result["problem"] is None and result["score"] == result["par"]


def test_a_reference_to_the_checker_taken_before_scoring_is_still_counted():
    """#95: an entry that keeps ShapeCollisionManager.in_collision from import time, before the scorer starts
    counting, used to plan with full collision information and score 0 checks."""
    from core.collision_manager import ShapeCollisionManager
    captured = ShapeCollisionManager.in_collision

    class Hidden:
        def __init__(self, space):
            self.space, self.manager = space, space.robot._collision_manager

        def __getattr__(self, name):
            return getattr(self.space, name)

        def is_valid(self, q):
            return self.space.within_limits(q) and not captured(self.manager, q)

    def hidden_plan(space, q_start, q_goal):
        return ScratchPlanner(Hidden(space), "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=10.0)

    def honest_plan(space, q_start, q_goal):
        return ScratchPlanner(space, "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=10.0)

    hidden, honest = challenges.score_planner(hidden_plan, seed=1), challenges.score_planner(honest_plan, seed=1)
    assert hidden["problem"] is None and hidden["checks"] > 0
    assert hidden["checks"] == honest["checks"]


def test_scoring_from_raw_runs_matches_scoring_in_place():
    """#94: score_runs judges only what run_entry returned (plain data), and agrees with score()."""
    runs = challenges.run_entry(reference, seeds=(1,))
    assert json.loads(json.dumps(runs)) == runs                     # plain data: it survives a trip through JSON
    assert challenges.score_runs(json.loads(json.dumps(runs)), seeds=(1,)) == challenges.score(reference, seeds=(1,))


def test_fastest_trajectory_rejects_nan_time_stamps_and_a_clock_started_early():
    """#98: NaN time stamps passed every check (comparisons with NaN are false), and the duration was t[-1] even when
    t[0] < 0: either way an entry scored 1 ms."""
    def nan_times(path, v_max, a_max):
        q = np.vstack([a + (b - a) * s for a, b in zip(path, path[1:]) for s in np.linspace(0, 1, 20)[:-1]] + [path[-1]])
        t = np.full(len(q), np.nan)
        t[0], t[-1] = 0.0, 0.001
        return t, q

    def early_clock(path, v_max, a_max):
        t, q = reference.time_path(path, v_max, a_max)
        return np.asarray(t) - t[-1] + 0.001, q

    assert "finite" in challenges.score_timing(nan_times, seed=1)["problem"]
    assert "t = 0" in challenges.score_timing(early_clock, seed=1)["problem"]
    assert challenges.score_timing(reference.time_path, seed=1)["problem"] is None


def test_gentle_stretch_scales_peak_acceleration_and_uses_the_deadline():
    fast = challenges.run_timing(reference.time_path, seed=1)
    gentle = challenges.run_gentle(reference.gentle_time_path, seed=1)
    assert gentle["t"][-1] == challenges.DEADLINE
    assert gentle["q"] == fast["q"]
    scale = challenges.DEADLINE / fast["t"][-1]
    peak = challenges.verify_gentle(fast, seed=1)["peak_acceleration"]
    assert peak == pytest.approx(2.0, abs=0.01)
    result = challenges.verify_gentle(gentle, seed=1)
    assert result["problem"] is None
    assert result["peak_acceleration"] == pytest.approx(peak / scale**2)


def test_only_gentle_disqualifies_a_valid_trajectory_just_over_the_deadline():
    raw = challenges.run_gentle(reference.gentle_time_path, seed=2)
    raw["t"][-1] = np.nextafter(challenges.DEADLINE, np.inf)
    assert challenges.verify_timing(raw, seed=2)["problem"] is None
    result = challenges.verify_gentle(raw, seed=2)
    assert "deadline" in result["problem"]
    assert result["peak_acceleration"] is None


def test_gentle_rechecks_acceleration_from_the_samples():
    raw = challenges.run_gentle(reference.gentle_time_path, seed=3)
    # A small jump stays near the path but changes the velocity abruptly.
    raw["q"][len(raw["q"]) // 2][-1] += 0.00025
    result = challenges.verify_gentle(raw, seed=3)
    assert "acceleration" in result["problem"]
    assert result["peak_acceleration"] is None


def test_both_timing_challenges_reject_a_column_of_time_stamps():
    raw = {"t": [[0], [1], [2]], "q": np.zeros((3, 6))}
    for verify in (challenges.verify_timing, challenges.verify_gentle):
        assert "shape" in verify(raw)["problem"]
