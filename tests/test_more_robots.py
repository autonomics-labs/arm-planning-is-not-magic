"""more-robots Phase 1: the UR3e and UR10e run through the same URDF loader, closed-form IK, capsule checker
and planners as the UR5, with Universal Robots' own collision meshes inside their capsules."""

import importlib.util
import math
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from core.collision_manager import ShapeCollisionManager
from core.kinematics.ur_kinematics import URKinematics
from core.kinematics.urdf_kinematics import _origin
from core.robot_model import ROBOTS, UR5RobotModel, URDFRobotModel, robot_model
from core.state_space import JointStateSpace
from planners import ScratchPlanner
from visualization.scene import scene_scale

REPO_ROOT = Path(__file__).resolve().parents[1]
E_SERIES = ("ur3e", "ur10e")
STEMS = ("base", "shoulder", "upperarm", "forearm", "wrist1", "wrist2", "wrist3")
LINKS = ("base_link", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link")

# Universal Robots' standard DH table ("DH parameters for calculations of kinematics and dynamics"):
# d1, a2, a3, d4, d5, d6 in metres; alpha = (pi/2, 0, 0, pi/2, -pi/2, 0).
UR_DH = {"ur3e": (0.15185, -0.24355, -0.2132, 0.13105, 0.08535, 0.0921),
         "ur10e": (0.1807, -0.6127, -0.57155, 0.17415, 0.11985, 0.11655)}

# Universal_Robots_ROS2_Description @ 0eb1a86 (meshes/NOTICE): config/<model>/default_kinematics.yaml joint
# origins and config/<model>/visual_parameters.yaml mesh_offset per link, both (xyz, rpy). Its base_link_inertia
# sits on base_link with rpy (0, 0, pi) (urdf/ur_macro.xacro) and every revolute axis is z.
UPSTREAM = {
    "ur3e": ((((0, 0, 0.15185), (0, 0, 0)), ((0, 0, 0), (1.570796327, 0, 0)), ((-0.24355, 0, 0), (0, 0, 0)),
              ((-0.2132, 0, 0.13105), (0, 0, 0)), ((0, -0.08535, -1.750557762378351e-11), (1.570796327, 0, 0)),
              ((0, 0.0921, -1.8890025766262e-11), (1.570796326589793, math.pi, math.pi))),
             (((0, 0, 0), (0, 0, math.pi)), ((0, 0, 0), (0, 0, math.pi)), ((0, 0, 0.12), (math.pi / 2, 0, -math.pi / 2)),
              ((0, 0, 0.027), (math.pi / 2, 0, -math.pi / 2)), ((0, 0, -0.104), (math.pi / 2, 0, 0)),
              ((0, 0, -0.08535), (0, 0, 0)), ((0, 0, -0.0921), (math.pi / 2, 0, 0)))),
    "ur10e": ((((0, 0, 0.1807), (0, 0, 0)), ((0, 0, 0), (1.570796327, 0, 0)), ((-0.6127, 0, 0), (0, 0, 0)),
               ((-0.57155, 0, 0.17415), (0, 0, 0)), ((0, -0.11985, -2.458164590756244e-11), (1.570796327, 0, 0)),
               ((0, 0.11655, -2.390480459346185e-11), (1.570796326589793, math.pi, math.pi))),
              (((0, 0, 0), (0, 0, math.pi)), ((0, 0, 0), (0, 0, math.pi)), ((0, 0, 0.1762), (math.pi / 2, 0, -math.pi / 2)),
               ((0, 0, 0.0393), (math.pi / 2, 0, -math.pi / 2)), ((0, 0, -0.135), (math.pi / 2, 0, 0)),
               ((0, 0, -0.12), (0, 0, 0)), ((0, -0.0005, -0.1168), (math.pi / 2, 0, 0)))),
}


def _transform(xyz, rpy):
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    T = np.eye(4)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = xyz
    return T


def _dh_fk(model, q):
    d1, a2, a3, d4, d5, d6 = UR_DH[model]
    a, d, alpha = (0, a2, a3, 0, 0, 0), (d1, 0, 0, d4, d5, d6), (math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0)
    T = np.eye(4)
    for i in range(6):
        ct, st, ca, sa = math.cos(q[i]), math.sin(q[i]), math.cos(alpha[i]), math.sin(alpha[i])
        T = T @ np.array([[ct, -st * ca, st * sa, a[i] * ct], [st, ct * ca, -ct * sa, a[i] * st], [0, sa, ca, d[i]], [0, 0, 0, 1]])
    return T


def test_registry_names_and_ur5_unchanged():
    """The three shipped arms and the UR5's model stay as they are; another arm may join (CONTRIBUTING, "How to add a
    robot"), and then it loads and its name round-trips like theirs."""
    assert {"ur5", "ur3e", "ur10e"} <= set(ROBOTS)
    assert [robot_model(n).name for n in ("ur5", "ur3e", "ur10e")] == ["UR5", "UR3e", "UR10e"]
    assert isinstance(robot_model("ur5"), UR5RobotModel) and UR5RobotModel().name == "UR5"
    assert all(isinstance(robot_model(n), URDFRobotModel) for n in ROBOTS)
    np.testing.assert_array_equal(robot_model("ur5").fk(np.full(6, 0.3)), UR5RobotModel().fk(np.full(6, 0.3)))
    with pytest.raises(ValueError, match="ur3e"):
        robot_model("panda")
    names = [robot_model(n).name for n in ROBOTS]
    assert [robot_model(name).name for name in names] == names                                   # names round-trip


def test_name_falls_back_to_the_file_name(tmp_path):
    """A URDF without <robot name> still gets a name (its file stem)."""
    text = ROBOTS["ur3e"].read_text().replace('<robot name="ur3e">', "<robot>")
    copy = ROBOTS["ur3e"].parent / "unnamed_ur3e_copy.urdf"           # next to the meshes it refers to
    try:
        copy.write_text(text)
        assert URDFRobotModel(urdf_path=copy).name == "unnamed_ur3e_copy"
    finally:
        copy.unlink()


@pytest.mark.parametrize("model", E_SERIES)
def test_fk_is_universal_robots_dh(model):
    """Up to a fixed base rotation (DH's base faces the other way) and a fixed tool rotation, our classic frames
    give exactly UR's DH forward kinematics."""
    robot = robot_model(model)
    base = np.diag([-1.0, -1.0, 1.0, 1.0])
    tool = np.linalg.inv(base @ robot.fk(np.zeros(6))) @ _dh_fk(model, np.zeros(6))
    assert np.linalg.norm(tool[:3, 3]) < 1e-12
    for q in np.random.default_rng(3).uniform(-np.pi, np.pi, (200, 6)):
        np.testing.assert_allclose(base @ robot.fk(q) @ tool, _dh_fk(model, q), atol=1e-12)


@pytest.mark.parametrize("model", E_SERIES)
def test_closed_form_ik_round_trip(model):
    robot = robot_model(model)
    ik = URKinematics(robot.kinematics)
    for q in np.random.default_rng(4).uniform(-np.pi, np.pi, (200, 6)):
        target = robot.fk(q)
        solutions = ik.inverse_kinematics(target)
        assert 1 <= len(solutions) <= 8
        assert max(np.abs(robot.fk(s) - target).max() for s in solutions) < 1e-9
        assert any(np.allclose(np.mod(s - q + np.pi, 2 * np.pi) - np.pi, 0, atol=1e-7) for s in solutions)


@pytest.mark.parametrize("model", E_SERIES)
def test_meshes_license_and_notice(model):
    meshes = REPO_ROOT / "robots" / model / "meshes"
    assert "BSD" in (meshes / "LICENSE").read_text() or "Redistribution" in (meshes / "LICENSE").read_text()
    notice = (meshes / "NOTICE").read_text()
    assert "0eb1a861f7772fceb38510d90fa2f98ec668070c" in notice and "BSD-3-Clause" in notice
    root = ET.parse(ROBOTS[model]).getroot()
    files = [v.find("geometry/mesh").get("filename") for v in root.iter("visual")]
    assert files == [f"meshes/collision/{stem}.stl" for stem in STEMS]
    assert all((ROBOTS[model].parent / f).stat().st_size > 0 for f in files)


@pytest.mark.parametrize("model", E_SERIES)
def test_mesh_frames_match_upstream_description(model):
    """Each mesh, placed by our URDF's visual origin, sits where Universal Robots' own description puts it."""
    robot = robot_model(model)
    root = ET.parse(ROBOTS[model]).getroot()
    visual = {link: _origin(root.find(f"link[@name='{link}']/visual/origin")) for link in LINKS}
    joints, offsets = UPSTREAM[model]
    for q in [np.zeros(6)] + list(np.random.default_rng(5).uniform(-np.pi, np.pi, (30, 6))):
        frames = robot.kinematics.link_transforms(q)
        T = _transform((0, 0, 0), (0, 0, math.pi))
        upstream = [T]
        for (xyz, rpy), angle in zip(joints, q):
            T = T @ _transform(xyz, rpy) @ _transform((0, 0, 0), (0, 0, angle))
            upstream.append(T)
        for link, up, offset in zip(LINKS, upstream, offsets):
            np.testing.assert_allclose(frames[link] @ visual[link], up @ _transform(*offset), atol=2e-6, err_msg=link)


def _demo00():
    spec = importlib.util.spec_from_file_location("demo00", REPO_ROOT / "demos" / "00_start_here.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("model", ROBOTS)
def test_demo00_scene_scaled_to_each_arm_still_needs_a_detour(model):
    demo = _demo00()
    robot = robot_model(model)
    scene = demo.SCENE.scaled(demo.fit_scale(robot))               # any arm in ROBOTS: no table to extend
    margin = robot_model(model)
    margin.set_collision_manager(ShapeCollisionManager(margin, scene.collision_shapes, link_radii=robot.link_radii + 0.005))
    assert not margin.in_collision(demo.Q_START) and not margin.in_collision(demo.Q_GOAL)   # >= 5 mm clear
    scene.apply_collision(robot)
    straight = [robot.in_collision(demo.Q_START + t * (demo.Q_GOAL - demo.Q_START)) for t in np.linspace(0, 1, 101)]
    assert sum(straight) >= 10                                         # the direct move is blocked
    path = ScratchPlanner(JointStateSpace(robot), "RRT-Connect", seed=1).plan(demo.Q_START, demo.Q_GOAL, timeout=10.0)
    assert path is not None



def test_demo00_scale_is_the_arms_reach_wherever_that_keeps_the_task():
    """fit_scale only moves away from scene_scale (the arm's reach and height) when the task needs it: the UR5 keeps
    exactly its scene and the UR10e its reach, while the UR3e's thick capsules need the obstacles a little further."""
    demo = _demo00()
    assert demo.fit_scale(robot_model("ur5")) == (1.0, 1.0, 1.0)
    for model in ("ur10e", "ur3e"):
        robot = robot_model(model)
        reach = tuple(round(float(k), 3) for k in scene_scale(robot, demo.Q_START))
        assert demo.task_holds(robot, demo.SCENE.scaled(reach)) == (demo.fit_scale(robot) == reach)
    assert demo.fit_scale(robot_model("ur10e")) == (1.428, 1.428, 1.567)

def test_demo00_runs_on_an_arm_added_only_to_robots(monkeypatch, capsys):
    """Registering an arm in ROBOTS is enough for `--robot`: demo 00 fits its scene, with no table to extend."""
    demo = _demo00()
    monkeypatch.setitem(ROBOTS, "spare-ur3e", ROBOTS["ur3e"])
    monkeypatch.setattr(sys, "argv", ["00_start_here.py", "--headless", "--robot", "spare-ur3e"])
    demo.main()
    assert "Robot: UR3e (scene scaled by" in capsys.readouterr().out


def test_scene_scale_follows_the_tool():
    """scene_scale maps the UR5's tool position at q onto another arm's (horizontal reach and height)."""
    for model in E_SERIES:
        robot, q = robot_model(model), np.array([0.0, -1.2, 1.2, -1.57, -1.57, 0.0])
        k, ref, tool = scene_scale(robot, q), UR5RobotModel().fk(q)[:3, 3], robot.fk(q)[:3, 3]
        assert np.isclose(np.hypot(*(ref[:2] * k[:2])), np.hypot(*tool[:2])) and np.isclose(ref[2] * k[2], tool[2])


@pytest.mark.parametrize("model", E_SERIES)
def test_demo07_runs_with_robot_flag(model):
    env = dict(os.environ, PYTHONPATH=str(REPO_ROOT))           # this checkout, not an installed copy
    result = subprocess.run([sys.executable, "demos/07_plan_and_time.py", "--headless", "--robot", model],
                            cwd=REPO_ROOT, env=env, capture_output=True, text=True, timeout=300)
    assert result.returncode == 0, result.stderr
    assert "smoothed" in result.stdout and "No path found" not in result.stdout


@pytest.mark.parametrize("model", ROBOTS)
def test_each_arm_ships_with_its_urdf_meshes_and_licence(model):
    """pyproject.toml packages every arm in ROBOTS with its URDF and mesh licence (CONTRIBUTING, "How to add a
    robot", step 4): a new arm left out would install without its model."""
    pyproject = (REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8")
    licences = re.search(r"^license-files = \[(.*?)\]", pyproject, re.M | re.S).group(1)
    assert f'"robots/{model}/meshes/LICENSE"' in licences
    data = re.search(rf'^"robots\.{model}" = \[(.*?)\]', pyproject, re.M | re.S)
    assert data and '"*.urdf"' in data.group(1) and '"meshes/LICENSE"' in data.group(1)
    assert (ROBOTS[model].parent / "__init__.py").exists()
