"""euclidean_distance: the joint-space distance planners steer by, identical on every machine.

np.linalg.norm on a 1-D array calls BLAS, which fuses the multiply-add on some CPUs (OpenBLAS on
linux/arm64), so seeded planner runs used to fork between arm64 and amd64 (12 of 16 seeded UR5
runs did). euclidean_distance rounds each square and each sum on its own instead.
"""

import math

import numpy as np
import pytest

from core.robot_model import UR5RobotModel, euclidean_distance

hypothesis = pytest.importorskip("hypothesis", reason="hypothesis not installed")
from hypothesis import given  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

vectors = st.integers(1, 7).flatmap(
    lambda n: st.tuples(*[st.lists(st.floats(-10, 10), min_size=n, max_size=n)] * 2))


@given(vectors)
def test_distance_is_plain_float_arithmetic(pair):
    """Bit-for-bit the textbook formula (so it can't depend on BLAS), and within an ulp or two of
    np.linalg.norm."""
    a, b = (np.array(v) for v in pair)
    expected = math.sqrt(sum((x - y) * (x - y) for x, y in zip(a.tolist(), b.tolist())))
    distance = euclidean_distance(a, b)
    assert distance == expected
    assert distance == pytest.approx(float(np.linalg.norm(a - b)), rel=1e-15, abs=1e-300)
    assert euclidean_distance(b, a) == distance


def test_robot_and_planners_use_it():
    robot = UR5RobotModel()
    q1, q2 = np.array([0.1, -1.2, 1.3, -0.4, 0.5, 2.0]), np.zeros(6)
    assert robot.distance(q1, q2) == euclidean_distance(q1, q2)
    from planners.scratch import compute_path_length
    assert compute_path_length([q2, q1, q2]) == 2 * euclidean_distance(q1, q2)
