"""The bundled URDF is the authority for geometry and joint limits."""

import xml.etree.ElementTree as ET
from collections import defaultdict
from itertools import product
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

from core.pose_utils import IKSolver
from core.robot_model import UR5RobotModel

URDF = Path(__file__).resolve().parents[1] / 'robots/ur5/ur5.urdf'


def test_limits_are_the_urdf_limits_and_cannot_be_mutated_by_callers():
    limits = [joint.find('limit') for joint in ET.parse(URDF).getroot().findall('joint')
              if joint.get('type') == 'revolute']
    expected = np.array([[float(limit.get(key)) for limit in limits] for key in ['lower', 'upper']])
    robot = UR5RobotModel()
    np.testing.assert_array_equal(robot.joint_limits(), expected)
    robot.joint_limits()[0][:] = 0
    np.testing.assert_array_equal(robot.joint_limits(), expected)


def test_every_link_matches_an_independent_urdf_reader():
    yourdfpy = pytest.importorskip('yourdfpy')
    reference = yourdfpy.URDF.load(URDF)
    robot = UR5RobotModel()
    lower, upper = robot.joint_limits()
    for q in np.random.default_rng(40).uniform(lower, upper, size=(20, 6)):
        reference.update_cfg(q)
        for name, transform in robot.kinematics.link_transforms(q).items():
            np.testing.assert_allclose(transform, reference.get_transform(name), atol=1e-12, rtol=0)
        # Collision queries use positions directly, without needing the named
        # transform dictionary. Check that path against an independent reader.
        names = ['base_link', 'shoulder_link', 'upper_arm_link', 'forearm_link',
                 'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'ee_link']
        expected = [reference.get_transform(name)[:3, 3] for name in names]
        elbow_offset = reference.joint_map['elbow_joint'].origin[:3, 3].copy()
        elbow_offset[1] = 0
        upper_arm_end = reference.get_transform('upper_arm_link') @ np.r_[elbow_offset, 1]
        expected.insert(3, upper_arm_end[:3])
        np.testing.assert_allclose(robot.link_positions(q), expected, atol=1e-12, rtol=0)


def test_stick_figure_collision_endpoints_and_meshcat_use_the_same_frames(monkeypatch):
    pytest.importorskip('meshcat')
    yourdfpy = pytest.importorskip('yourdfpy')  # an independent parse of the visuals to check against
    from core.collision_manager import ShapeCollisionManager, Sphere
    from visualization.meshcat_visualizer import MeshcatVisualizer
    from visualization.robot_visualizer import RobotVisualizer

    # Mock the transport only: parse the real URDF and exercise the actual
    # renderer. Each node retains the transform sent to the browser.
    nodes = defaultdict(MagicMock)
    server = MagicMock()
    server.__getitem__.side_effect = nodes.__getitem__
    monkeypatch.setattr('visualization.meshcat_visualizer.meshcat.Visualizer', lambda: server)
    robot = UR5RobotModel()
    meshcat = MeshcatVisualizer(open_browser=False)
    stick = RobotVisualizer(robot)
    endpoints = []

    class CaptureSphere(Sphere):
        @classmethod
        def segment_distances(cls, shapes, p1, p2, max_distance=np.inf):
            endpoints.append((p1.copy(), p2.copy()))
            return np.zeros((len(shapes), len(p1)))

    collision = ShapeCollisionManager(robot, [CaptureSphere(np.zeros(3), 10.)],
                                      floor_z=None, self_collision=False)
    reference = yourdfpy.URDF.load(str(URDF), load_meshes=False)
    cylinder_alignment = np.eye(4)
    cylinder_alignment[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    for q in np.random.default_rng(42).uniform(*robot.joint_limits(), size=(20, 6)):
        points = robot.link_positions(q)
        np.testing.assert_allclose(stick.compute_joint_positions(q), points, atol=1e-9, rtol=0)
        endpoints.clear()
        assert collision.in_collision(q)
        # The 8 chain capsules come first, then the joint housings (#86).
        np.testing.assert_allclose(endpoints[0][0][:len(points) - 1], points[:-1], atol=1e-9, rtol=0)
        np.testing.assert_allclose(endpoints[0][1][:len(points) - 1], points[1:], atol=1e-9, rtol=0)
        starts, ends = robot.capsule_segments(q)
        np.testing.assert_allclose(endpoints[0][0], starts, atol=1e-9, rtol=0)
        np.testing.assert_allclose(endpoints[0][1], ends, atol=1e-9, rtol=0)
        meshcat.set_joint_positions(q)
        frames = robot.kinematics.link_transforms(q)
        for link in reference.link_map.values():
            for i, visual in enumerate(link.visuals):
                expected = frames[link.name] @ visual.origin
                if visual.geometry.cylinder is not None:
                    expected = expected @ cylinder_alignment
                sent = nodes[f'robot/{link.name}/visual_{i}'].set_transform.call_args.args[0]
                np.testing.assert_allclose(sent, expected, atol=1e-9, rtol=0)


def test_a_changed_urdf_drives_fk_ik_limits_and_collision_radii(tmp_path):
    tree = ET.parse(URDF)
    root = tree.getroot()
    root.find("joint[@name='shoulder_pan_joint']/origin").set('xyz', '0 0 0.12')
    root.find("joint[@name='elbow_joint']/origin").set('xyz', '0 -0.1197 0.5')
    root.find("joint[@name='elbow_joint']/limit").set('lower', '-2.5')
    root.find("link[@name='upper_arm_link']/collision/geometry/cylinder").set('radius', '0.085')
    root.find("link[@name='upper_arm_link']/collision/geometry/cylinder").set('length', '0.5')
    root.find("link[@name='upper_arm_link']/collision/origin").set('xyz', '0 0 0.25')
    path = tmp_path / 'changed.urdf'
    tree.write(path)
    robot = UR5RobotModel(urdf_path=path)
    q = np.array([.5, -1., 1.5, -.7, .8, .2])
    target = robot.fk(q)
    assert not np.allclose(target, UR5RobotModel().fk(q))
    assert robot.joint_limits()[0][2] == -2.5
    assert robot.link_radii[2] > UR5RobotModel().link_radii[2]
    upper_arm_end = robot.kinematics.link_transforms(q)['upper_arm_link'] @ [0, 0, .5, 1]
    np.testing.assert_allclose(robot.link_positions(q)[3], upper_arm_end[:3], atol=1e-12)
    result = IKSolver(robot).solve(target, reference_q=q)
    assert result is not None
    np.testing.assert_allclose(robot.fk(result), target, atol=1e-9, rtol=0)


def test_static_urdf_is_parsed_once_for_multiple_models_and_proxies(tmp_path, monkeypatch):
    path = tmp_path / 'cached.urdf'
    path.write_bytes(URDF.read_bytes())
    parse = ET.parse
    calls = []

    def counted_parse(*args, **kwargs):
        calls.append(args[0])
        return parse(*args, **kwargs)

    monkeypatch.setattr(ET, 'parse', counted_parse)
    first, second = UR5RobotModel(urdf_path=path), UR5RobotModel(urdf_path=path)
    np.testing.assert_array_equal(first.link_radii, second.link_radii)
    assert calls == [path.resolve()]


def test_analytic_ik_rejects_a_urdf_with_incompatible_axes(tmp_path):
    tree = ET.parse(URDF)
    tree.getroot().find("joint[@name='elbow_joint']/axis").set('xyz', '1 0 0')
    path = tmp_path / 'incompatible.urdf'
    tree.write(path)
    with pytest.raises(ValueError, match='parallel-axis UR'):
        IKSolver(UR5RobotModel(urdf_path=path))


@pytest.mark.parametrize('q', [[], np.zeros(5), np.zeros((6, 1)), [0, 0, 0, 0, 0, np.nan]])
def test_fk_rejects_malformed_or_nonfinite_configurations(q):
    with pytest.raises(ValueError, match='configuration'):
        UR5RobotModel().fk(q)


def test_capsules_enclose_the_urdf_collision_bodies_at_random_configurations():
    yourdfpy = pytest.importorskip('yourdfpy')
    reference = yourdfpy.URDF.load(URDF)
    robot = UR5RobotModel()
    # The virtual upper-arm end inserts a connector, so forearm uses segment 4.
    links = ['base_link', 'shoulder_link', 'upper_arm_link', None,
             'forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link']
    for q in np.random.default_rng(41).uniform(-np.pi, np.pi, size=(10, 6)):
        reference.update_cfg(q)
        positions = robot.link_positions(q)
        for i, name in enumerate(links):
            if name is None:
                continue
            for collision in reference.link_map[name].collisions:
                if (collision.name or '').startswith('housing'):
                    continue                # its own capsule: checked in tests/test_ur5_meshes.py
                geometry = collision.geometry
                if geometry.box is not None:
                    half = np.array(geometry.box.size) / 2
                    local = np.array(list(product([-1, 1], repeat=3))) * half
                else:
                    cylinder = geometry.cylinder
                    angles = np.linspace(0, 2*np.pi, 32)
                    local = np.array([[cylinder.radius*np.cos(a), cylinder.radius*np.sin(a), z]
                                      for a in angles for z in [-cylinder.length/2, cylinder.length/2]])
                transform = reference.get_transform(name) @ collision.origin
                points = local @ transform[:3, :3].T + transform[:3, 3]
                start, end = positions[i:i+2]
                direction = end-start
                t = np.clip((points-start) @ direction / (direction @ direction), 0, 1)
                distances = np.linalg.norm(points-start-t[:, None]*direction, axis=1)
                assert distances.max() <= robot.link_radii[i] + 1e-10
