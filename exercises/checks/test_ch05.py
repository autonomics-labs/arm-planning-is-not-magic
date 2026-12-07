"""Checks for exercises/ch05_sampling_based_planning.py"""

import numpy as np
import pytest

from exercises import load

ex = load("05")


def test_nearest_picks_the_closest_node():
    nodes = [np.array([0.0, 0.0]), np.array([1.0, 1.0]), np.array([0.2, -0.1])]
    assert ex.nearest(nodes, np.array([0.3, 0.0])) == 2, "Node 2 at (0.2, -0.1) is closest to (0.3, 0)."


def test_nearest_returns_an_index_not_a_node():
    index = ex.nearest([np.zeros(3), np.ones(3)], np.ones(3) * 0.9)
    assert isinstance(index, (int, np.integer)) and index == 1, "Return the index of the node (an int)."


def test_steer_reaches_a_close_sample():
    q = ex.steer(np.array([0.0, 0.0]), np.array([0.03, 0.04]), step=0.1)
    np.testing.assert_allclose(q, [0.03, 0.04], err_msg="q_rand is only 0.05 away: return it unchanged.")


def test_steer_takes_exactly_one_step_toward_a_far_sample():
    q_near, q_rand = np.array([1.0, 1.0, 1.0]), np.array([4.0, 5.0, 1.0])  # 5 away
    q = ex.steer(q_near, q_rand, step=0.5)
    assert np.linalg.norm(q - q_near) == pytest.approx(0.5), "The step must be exactly `step` long."
    np.testing.assert_allclose(q, [1.3, 1.4, 1.0], err_msg="Step along the straight line toward q_rand.")


def test_steer_does_not_modify_its_inputs():
    q_near, q_rand = np.array([0.0, 0.0]), np.array([3.0, 4.0])
    ex.steer(q_near, q_rand, step=1.0)
    np.testing.assert_array_equal(q_near, [0.0, 0.0], err_msg="steer() changed q_near in place.")
    np.testing.assert_array_equal(q_rand, [3.0, 4.0], err_msg="steer() changed q_rand in place.")


def test_a_tiny_rrt_built_from_your_functions_reaches_the_goal():
    # Empty 2D world: grow a tree with your nearest() and steer() until it touches the goal.
    rng = np.random.default_rng(0)
    goal = np.array([0.9, 0.9])
    nodes = [np.array([0.0, 0.0])]
    for _ in range(2000):
        q_rand = goal if rng.random() < 0.1 else rng.uniform(-1, 1, size=2)
        nodes.append(ex.steer(nodes[ex.nearest(nodes, q_rand)], q_rand, step=0.1))
        if np.linalg.norm(nodes[-1] - goal) < 1e-9:
            return
    pytest.fail("A goal-biased RRT using your functions never reached the goal in 2000 iterations.")
