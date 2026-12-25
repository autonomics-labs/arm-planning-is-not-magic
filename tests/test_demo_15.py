"""Demo 15 (production speed): the helpers behind its tables hold the facts the chapter will state."""

import importlib

import numpy as np

from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace

demo15 = importlib.import_module("demos.15_production_speed")
ROBOT = UR5RobotModel()
MANAGER = demo15.demo00.SCENE.apply_collision(ROBOT)


def test_the_batch_checker_is_cheaper_per_configuration_in_a_big_batch():
    scalar, rows, rate = demo15.per_check_cost(ROBOT, MANAGER, 300)    # asserts batch == scalar on all 300
    assert 0.2 < rate < 0.95 and [b for b, _ in rows] == list(demo15.BATCH_SIZES)


def test_free_edges_are_free_and_have_the_asked_length():
    space = JointStateSpace(ROBOT)
    edges = demo15.free_edges(space, 10, count=5)
    assert len(edges) >= 3
    for a, b in edges:
        samples = np.array(space.discretize(a, b, demo15.EDGE_STEP))
        assert len(samples) == 10 and not MANAGER.in_collision_batch(samples).any()


def test_batched_planning_finds_the_same_paths():
    _, same = demo15.plan_cost(JointStateSpace(ROBOT), range(1, 3))
    assert same


def test_spheres_never_call_a_free_configuration_colliding():
    rows = demo15.sphere_cost(ROBOT, MANAGER, 300)
    assert all(invented == 0 for *_, invented in rows)
    assert rows[0][3] >= rows[-1][3], "more spheres must not miss more collisions"


def test_a_thin_model_plans_paths_the_capsules_reject_and_capsules_do_not():
    rows = dict((name.split()[0], valid) for name, _, valid in demo15.path_validity(ROBOT, MANAGER, range(1, 6)))
    assert rows["capsules"] == 5 and rows["1"] < rows["capsules"]


def test_quick_run_prints_every_section(capsys):
    import sys
    argv, sys.argv = sys.argv, ["15_production_speed.py", "--quick", "--headless"]
    try:
        demo15.main()
    finally:
        sys.argv = argv
    out = capsys.readouterr().out
    for marker in ("1. One check", "2. One free edge", "3. RRT-Connect", "4. Sphere model", "5. Plan with a model"):
        assert marker in out
