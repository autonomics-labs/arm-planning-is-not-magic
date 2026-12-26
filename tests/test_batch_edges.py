"""Edge checking in batches (chapter 15): switching it on must not change what a planner finds."""

import numpy as np
import pytest

import planners.scratch as scratch
from core.collision_manager import ShapeCollisionManager, Sphere
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from planners import ScratchPlanner
from tests.test_scratch_planners import DEMO09_GOAL, DEMO09_START, _make_demo09_space


def _plan(space, name, seed, batch, **kwargs):
    space.batch_edges = batch
    try:
        return ScratchPlanner(space, name, seed=seed, **kwargs).plan(DEMO09_START, DEMO09_GOAL, timeout=20.0)
    finally:
        space.batch_edges = False


def test_batching_is_off_by_default():
    assert JointStateSpace.batch_edges is False


@pytest.mark.parametrize("name", ["RRT", "RRT-Connect", "PRM"])
@pytest.mark.parametrize("seed", [1, 2])
def test_same_path_with_and_without_edge_batching(name, seed):
    space = _make_demo09_space()
    plain, batched = _plan(space, name, seed, False), _plan(space, name, seed, True)
    assert plain is not None
    assert len(plain) == len(batched)
    np.testing.assert_array_equal(np.array(plain), np.array(batched))


def test_rrt_star_finds_the_same_path_with_edge_batching():
    robot = UR5RobotModel(collision_manager=None)
    robot.set_collision_manager(ShapeCollisionManager(robot, [Sphere(np.array([0.3, 0.3, 0.42]), 0.07)]))
    space = JointStateSpace(robot)
    plain, batched = _plan(space, "RRT*", 1, False, max_iters=3000), _plan(space, "RRT*", 1, True, max_iters=3000)
    assert plain is not None
    np.testing.assert_array_equal(np.array(plain), np.array(batched))


def test_every_recorded_edge_gets_the_same_verdict():
    space = _make_demo09_space()
    edges, original = [], scratch._edge_free

    def record(state_space, a, b, step, stats):
        verdict = original(state_space, a, b, step, stats)
        edges.append((a.copy(), b.copy(), verdict))
        return verdict

    scratch._edge_free = record
    try:
        ScratchPlanner(space, "RRT-Connect", seed=1).plan(DEMO09_START, DEMO09_GOAL, timeout=20.0)
    finally:
        scratch._edge_free = original
    assert any(v for *_, v in edges) and not all(v for *_, v in edges)
    space.batch_edges = True
    try:
        assert [scratch._edge_free(space, a, b, 0.1, {"collision_checks": 0}) for a, b, _ in edges] == [v for *_, v in edges]
    finally:
        space.batch_edges = False


def test_a_blocked_edge_exits_after_the_first_chunk():
    space = _make_demo09_space()
    space.batch_edges = True
    stats = {"collision_checks": 0}
    try:
        assert not scratch._edge_free(space, DEMO09_START, DEMO09_GOAL, 0.01, stats)    # 150+ samples, blocked
    finally:
        space.batch_edges = False
    assert stats["collision_checks"] <= 4, "a blocked edge must stop after the first chunk of samples"
