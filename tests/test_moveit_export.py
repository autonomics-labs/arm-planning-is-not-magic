"""tools/moveit_export.py writes files MoveIt 2 can load (appendix A4). No ROS needed to run these tests.

The .scene files are parsed with a reader written from MoveIt's grammar (PlanningScene::loadGeometryFromStream), and
the reader is itself checked against MoveIt's own test fixture. Loading the files into a real MoveIt 2.12 (Jazzy) is
appendix A4's optional walkthrough (tools/moveit_check/).
"""

import importlib.util
import re
from pathlib import Path

import numpy as np
import pytest

from core.collision_manager import Box, Cylinder, Sphere
from core.kinematics.urdf_kinematics import URDFKinematics
from visualization.scene import SceneObstacle

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("moveit_export", ROOT / "tools" / "moveit_export.py")
moveit_export = importlib.util.module_from_spec(spec)
spec.loader.exec_module(moveit_export)

# MoveIt's own fixture (moveit_core/planning_scene/test/test_planning_scene.cpp, loadGoodSceneGeometryOldFormat).
MOVEIT_FIXTURE = ("foobar_scene\n* foo\n2\nbox\n.77 0.39 0.05\n0 0 0.025\n0 0 0 1\n0.82 0.75 0.60 1\n"
                  "box\n.77 0.39 0.05\n0 0 1.445\n0 0 0 1\n0.82 0.75 0.60 1\n.\n")
DIMENSIONS = {"box": 3, "sphere": 1, "cylinder": 2, "cone": 2}


def read_scene(text):
    """Parse MoveIt's .scene format (both versions) into (name, {object: [(shape, dims, position)]})."""
    lines = [line.strip() for line in text.splitlines()]

    def numbers(line, count):
        values = [float(v) for v in line.split()]
        assert len(values) == count, f"expected {count} numbers in {line!r}"
        return values

    name, i, objects = lines[0], 1, {}
    while lines[i] != ".":
        assert lines[i].startswith("* "), f"expected '* object_id', got {lines[i]!r}"
        object_id = lines[i][2:]
        i += 1
        new_format = len(lines[i].split()) == 3            # an object pose comes first since MoveIt 2
        if new_format:
            numbers(lines[i], 3), numbers(lines[i + 1], 4)
            i += 2
        shapes = []
        for _ in range(int(lines[i + 0])):
            kind = lines[i + 1]
            dims = numbers(lines[i + 2], DIMENSIONS[kind])
            position = numbers(lines[i + 3], 3)
            numbers(lines[i + 4], 4), numbers(lines[i + 5], 4)  # orientation, colour
            shapes.append((kind, dims, position))
            i += 5
        i += 1
        if new_format:
            i += 1 + 2 * int(lines[i])                          # subframes: a count, then a name and pose each
        objects[object_id] = shapes
    return name, objects


def test_reader_accepts_moveits_own_fixture():
    name, objects = read_scene(MOVEIT_FIXTURE)
    assert name == "foobar_scene"
    assert [kind for kind, _, _ in objects["foo"]] == ["box", "box"]
    assert objects["foo"][1][2] == [0.0, 0.0, 1.445]


def test_demo00_scene_matches_the_course_obstacles(tmp_path):
    moveit_export.export(tmp_path)
    name, objects = read_scene((tmp_path / "demo00.scene").read_text())
    demo = moveit_export.load_demo("00_start_here")
    assert name == "course_demo_00"
    assert list(objects) == ["diagonal_slab", "side_pillar", "upper_sphere"]
    for obstacle, shapes in zip(demo.SCENE.obstacles, objects.values()):
        (kind, dims, position), = shapes
        shape = obstacle.shape
        assert np.allclose(position, shape.center)
        if isinstance(shape, Box):
            assert kind == "box" and np.allclose(dims, shape.size)       # full side lengths in both
        else:
            assert isinstance(shape, Sphere) and kind == "sphere" and np.isclose(dims[0], shape.radius)


def test_cylinder_is_written_radius_then_height():
    # MoveIt 2.12 reads this line as radius, then length (checked by loading it: dimensions [height, radius]).
    text = moveit_export.scene_text("t", [SceneObstacle(shape=Cylinder(np.array([0.6, 0.0, 0.3]), 0.05, 0.3))])
    (_, objects) = read_scene(text)
    assert objects["obstacle_0"] == [("cylinder", [0.05, 0.3], [0.6, 0.0, 0.3])]


def test_joint_limits_cover_every_joint_with_float_values(tmp_path):
    moveit_export.export(tmp_path)
    text = (tmp_path / "joint_limits.yaml").read_text()
    names = re.findall(r"^  (\w+):$", text, re.M)
    assert names == [joint.name for joint in URDFKinematics().joints]
    # ROS 2 parameters are typed: an integer max_velocity makes MoveIt refuse to start.
    values = re.findall(r"^    (?:min|max)_\w+: (\S+)$", text, re.M)
    assert len(values) == 6 * 5 and all("." in v for v in values)
    assert re.findall(r"max_velocity: (\S+)", text) == ["2.0"] * 6


def test_edge_resolution_is_converted_to_moveits_extent(tmp_path):
    moveit_export.export(tmp_path)
    fraction = float(re.search(r"longest_valid_segment_fraction: (\S+)", (tmp_path / "ompl_planning.yaml").read_text())[1])
    # MoveIt's extent is the SUM of the joint ranges (69.1 rad for UR's UR5), not OMPL's Euclidean diagonal (28.8 rad).
    assert fraction * 69.115 == pytest.approx(moveit_export.OMPL_EDGE_STEP, rel=1e-3)
    assert fraction < moveit_export.OMPL_EDGE_STEP / 28.79


def test_ompl_file_is_a_complete_pipeline(tmp_path):
    yaml = pytest.importorskip("yaml")
    moveit_export.export(tmp_path, group="ur_manipulator")
    pipeline = yaml.safe_load((tmp_path / "ompl_planning.yaml").read_text())
    assert pipeline["planning_plugins"] == ["ompl_interface/OMPLPlanner"]
    assert pipeline["response_adapters"][-1].endswith("ValidateSolution")
    group = pipeline["ur_manipulator"]
    assert set(group["planner_configs"]) <= set(pipeline["planner_configs"])
    assert pipeline["planner_configs"][group["default_planner_config"]]["type"] == "geometric::RRTConnect"


def test_cli_writes_three_files(tmp_path, capsys):
    moveit_export.main(["--out", str(tmp_path / "out")])
    assert sorted(p.name for p in (tmp_path / "out").iterdir()) == ["demo00.scene", "joint_limits.yaml", "ompl_planning.yaml"]
    assert capsys.readouterr().out.count("wrote") == 3
