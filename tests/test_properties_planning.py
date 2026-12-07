"""Property-based tests for the from-scratch planners and path smoothing (Hypothesis).

Uses the Chapter 01 two-link planar arm with random disk obstacles: cheap enough to plan
dozens of times in a second, and every planner and the smoother treat it like the UR5.
"""

import numpy as np
import pytest

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import HealthCheck, assume, given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

from core.path_smoothing import smooth_path  # noqa: E402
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
    np.random.seed(seed)     # shortcut_smoothing draws from NumPy's global generator
    smoothed = smooth_path(path, collision_check=robot.in_collision, step_size=EDGE_STEP,
                           joint_limits=(lower, upper))
    assert np.array_equal(smoothed[0], q_start) and np.array_equal(smoothed[-1], q_goal)
    assert np.all(smoothed >= lower) and np.all(smoothed <= upper)
    assert _edges_are_free(space, list(smoothed), EDGE_STEP)
