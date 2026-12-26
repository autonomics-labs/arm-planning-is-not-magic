"""Demo 14 (optimization-based planning): the 2-D toy keeps each seed's side, and the wall keeps the seed's route."""

import importlib

import numpy as np
import pytest

from core.robot_model import UR5RobotModel
from planners.chomp import path_is_free
from planners.trajopt import trajopt

demo = importlib.import_module("demos.14_optimization_planning")
demo00 = importlib.import_module("demos.00_start_here")


def test_toy_every_optimizer_ends_on_its_seeds_side_with_its_margin():
    for bulge in (-0.15, 0.15):
        for name, method in demo.TOY_METHODS.items():
            path = method(demo.toy_seed(bulge))
            assert np.sign(path[demo.TOY_WAYPOINTS // 2, 1]) == np.sign(bulge), f"{name} switched sides from bulge {bulge}"
            assert demo.toy_clearance(path).min() > 0.0, f"{name} ended inside the disk"


def test_toy_prints_a_table_with_one_row_per_bulge(capsys):
    demo.toy()
    out = capsys.readouterr().out
    assert all(f"{b:+.2f}" in out for b in demo.TOY_BULGES) and "its seed bulged to" in out


@pytest.mark.slow
@pytest.mark.timeout(300)      # about 1 s here, but CI has stalled for 30 s
def test_wall_a_seed_through_the_low_window_stays_there_and_one_round_the_end_stays_round():
    robot = UR5RobotModel()
    checker = demo.WINDOWS.apply_collision(robot)
    bodies = demo.BodyPoints(checker)
    for seed, through in ((4, True), (1, False)):                # seed 4 goes through the window, seed 1 round the end
        sampled = demo.seed_path(robot, demo00.Q_START, demo00.Q_GOAL, seed)
        result = trajopt(checker, demo00.Q_START, demo00.Q_GOAL, initial=sampled, waypoints=20, iterations=15)
        assert result.collision_free and path_is_free(checker, result.path, 0.01)
        assert (demo.wall_crossing(bodies, sampled) > demo.WALL_Y0) == through
        assert (demo.wall_crossing(bodies, result.path) > demo.WALL_Y0) == through, f"seed {seed} switched routes"
