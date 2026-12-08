"""Property-based tests for the from-scratch planners and path smoothing (Hypothesis).

Uses the Chapter 01 two-link planar arm with random disk obstacles: cheap enough to plan
dozens of times in a second, and every planner and the smoother treat it like the UR5.
"""

import numpy as np
import pytest

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import HealthCheck, assume, given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

from core.path_smoothing import POINT_SHORTCUT_REFINE, smooth_path  # noqa: E402
from core.state_space import JointStateSpace  # noqa: E402
from planners.scratch import SCRATCH_PLANNERS  # noqa: E402
from tools.export_fixtures import Planar2LinkRobot  # noqa: E402

FAST = settings(max_examples=40,
                suppress_health_check=[HealthCheck.too_slow, HealthCheck.filter_too_much])
EDGE_STEP = 0.05

obstacles = st.lists(st.fixed_dictionaries({
    "cx": st.floats(-1.6, 1.6), "cy": st.floats(-1.6, 1.6), "radius": st.floats(0.05, 0.5),
}), max_size=3)
configuration = st.tuples(st.floats(-np.pi, np.pi), st.floats(-np.pi, np.pi)).map(np.array)


def _edges_are_free(space, path, step):
    return all(space.is_valid(q) for a, b in zip(path, path[1:]) for q in space.discretize(a, b, step))


@FAST
@given(obstacles, configuration, configuration, st.integers(0, 2**31 - 1),
       st.sampled_from(sorted(SCRATCH_PLANNERS)))
def test_planner_paths_are_valid_and_reproducible(scene, q_start, q_goal, seed, algorithm):
    """A found path starts and ends exactly at the request, every edge is collision-free at
    the planner's own resolution, and the same seed gives the same path, bit for bit."""
    robot = Planar2LinkRobot(scene)
    space = JointStateSpace(robot)
    assume(space.is_valid(q_start) and space.is_valid(q_goal))

    def plan():
        # max_iters (not the wall-clock timeout) ends a failing search, so runs are repeatable.
        return SCRATCH_PLANNERS[algorithm](space, q_start, q_goal, seed=seed, max_iters=300,
                                           timeout=60.0, edge_step=EDGE_STEP)[0]

    path, again = plan(), plan()
    assert (path is None) == (again is None)
    if path is None:
        return
    assert len(path) == len(again) and all(np.array_equal(a, b) for a, b in zip(path, again))
    assert np.array_equal(path[0], q_start) and np.array_equal(path[-1], q_goal)
    assert _edges_are_free(space, path, EDGE_STEP)

    # Smoothing may cut corners and round them, but never into an obstacle or past a limit.
    lower, upper = robot.joint_limits()
    smoothed = smooth_path(path, collision_check=robot.in_collision, step_size=EDGE_STEP,
                           joint_limits=(lower, upper), rng=seed)
    assert np.array_equal(smoothed[0], q_start) and np.array_equal(smoothed[-1], q_goal)
    assert np.all(smoothed >= lower) and np.all(smoothed <= upper)
    assert _edges_are_free(space, list(smoothed), EDGE_STEP)


@FAST
@given(obstacles, configuration, configuration, st.integers(0, 2**31 - 1),
       st.sampled_from(sorted(SCRATCH_PLANNERS)))
def test_point_shortcuts_and_rounded_corners_stay_clear_at_the_fine_step(scene, q_start, q_goal, seed, algorithm):
    """smooth_path's opt-in steps, shortcuts between points on the path and corners rounded one by one, check
    everything new POINT_SHORTCUT_REFINE times more finely than step_size. A path clear at that finer step stays
    clear at it, inside the joint limits, from the same start to the same goal."""
    robot = Planar2LinkRobot(scene)
    space = JointStateSpace(robot)
    assume(space.is_valid(q_start) and space.is_valid(q_goal))
    fine = EDGE_STEP / POINT_SHORTCUT_REFINE
    path = SCRATCH_PLANNERS[algorithm](space, q_start, q_goal, seed=seed, max_iters=300, timeout=60.0,
                                       edge_step=fine)[0]
    assume(path is not None)

    lower, upper = robot.joint_limits()
    smoothed = smooth_path(path, collision_check=robot.in_collision, step_size=EDGE_STEP,
                           joint_limits=(lower, upper), rng=seed, shortcuts="points", round_corners=True)
    assert np.array_equal(smoothed[0], q_start) and np.array_equal(smoothed[-1], q_goal)
    assert np.all(smoothed >= lower) and np.all(smoothed <= upper)
    assert _edges_are_free(space, list(smoothed), fine)


@settings(FAST, max_examples=25)
@given(obstacles, configuration, configuration, st.integers(0, 2**31 - 1),
       st.sampled_from(sorted(SCRATCH_PLANNERS)), st.integers(0, 2**31 - 1))
def test_seeded_planners_ignore_global_state_and_keep_inputs(scene, q_start, q_goal, seed,
                                                             algorithm, other_seed):
    """A seeded run depends on its seed alone: NumPy's global generator can't change it, every
    event it reports repeats exactly, and the start and goal arrays come back untouched."""
    robot = Planar2LinkRobot(scene)
    space = JointStateSpace(robot)
    assume(space.is_valid(q_start) and space.is_valid(q_goal))
    start, goal = q_start.copy(), q_goal.copy()

    def plan(global_seed):
        np.random.seed(global_seed)
        events = []
        path, stats = SCRATCH_PLANNERS[algorithm](
            space, q_start, q_goal, seed=seed, max_iters=200, timeout=60.0, edge_step=EDGE_STEP,
            on_event=lambda kind, data: events.append((kind, repr(data))))
        return path, stats, events

    (path, stats, events), (path2, stats2, events2) = plan(other_seed), plan(other_seed + 1)
    assert events == events2
    assert stats["collision_checks"] == stats2["collision_checks"] and stats["nodes"] == stats2["nodes"]
    assert (path is None) == (path2 is None)
    if path is not None:
        assert all(np.array_equal(a, b) for a, b in zip(path, path2))
    assert np.array_equal(q_start, start) and np.array_equal(q_goal, goal)
