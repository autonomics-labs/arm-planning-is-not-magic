"""Tests for #67 real UR5 visual meshes, geometry alignment, and unchanged collision capsules."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from core.kinematics import URDFKinematics, URKinematics
from core.robot_model import UR5RobotModel

REPO_ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = REPO_ROOT / "robots" / "ur5" / "ur5.urdf"
MESHES_DIR = REPO_ROOT / "robots" / "ur5" / "meshes"

EXPECTED_VISUAL_STEMS = (
    "base",
    "shoulder",
    "upperarm",
    "forearm",
    "wrist1",
    "wrist2",
    "wrist3",
)

# Committed capsule radii derived from robots/ur5/ur5.urdf <collision> primitives.
EXPECTED_LINK_RADII = np.array(
    [
        0.075,
        0.09604686356149272,
        0.06,                   # the upper arm's real tube is 58.7 mm in radius (#86)
        0.06,
        0.04242640687119285,
        0.062098711741871114,
        0.04635,
        0.04495000000000005,
    ]
)


def _parse_xyz(text: str) -> np.ndarray:
    return np.fromstring(text, sep=" ", dtype=float)


def test_urdf_visual_meshes_license_and_notice_exist():
    """Every <mesh filename> in ur5.urdf exists with identity origin, alongside LICENSE/NOTICE."""
    assert (MESHES_DIR / "LICENSE").is_file()
    notice = MESHES_DIR / "NOTICE"
    assert notice.is_file()
    notice_text = notice.read_text(encoding="utf-8")
    assert "Universal Robots" in notice_text
    assert "BSD-3-Clause" in notice_text

    root = ET.parse(URDF_PATH).getroot()
    mesh_filenames: list[str] = []
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            mesh_el = visual.find("geometry/mesh")
            if mesh_el is None:
                continue
            filename = mesh_el.attrib["filename"]
            mesh_filenames.append(filename)
            origin = visual.find("origin")
            assert origin is not None
            np.testing.assert_allclose(_parse_xyz(origin.attrib["xyz"]), 0.0, atol=1e-12)
            np.testing.assert_allclose(_parse_xyz(origin.attrib["rpy"]), 0.0, atol=1e-12)
            resolved = URDF_PATH.parent / filename
            assert resolved.is_file() and resolved.stat().st_size > 0

    expected_paths = [f"meshes/visual/{stem}.dae" for stem in EXPECTED_VISUAL_STEMS]
    assert mesh_filenames == expected_paths
    for stem in EXPECTED_VISUAL_STEMS:
        stl_path = MESHES_DIR / "collision" / f"{stem}.stl"
        assert stl_path.is_file() and stl_path.stat().st_size > 0


def test_collision_capsules_and_kinematics_unchanged():
    """The capsule radii are pinned, and FK/IK still agree (meshes are display-only)."""
    robot = UR5RobotModel()
    np.testing.assert_allclose(robot.link_radii, EXPECTED_LINK_RADII, rtol=0.0, atol=1e-12)

    kin = URDFKinematics(URDF_PATH)
    ik = URKinematics(kin)
    rng = np.random.default_rng(7)
    for _ in range(10):
        q = rng.uniform([-np.pi] * 6, [np.pi] * 6)
        pose = kin.forward_kinematics(q)
        solutions = ik.inverse_kinematics(pose)
        assert len(solutions) >= 1
        errors = [
            float(np.linalg.norm(kin.forward_kinematics(sol) - pose)) for sol in solutions
        ]
        assert min(errors) < 1e-10
        assert robot.link_positions(q).shape == (9, 3)


def test_yourdfpy_loads_urdf_with_mesh_visuals():
    """yourdfpy loads ur5.urdf with load_meshes=False and resolves all 7 visual meshes."""
    yourdfpy = pytest.importorskip("yourdfpy", reason="yourdfpy not installed")
    urdf = yourdfpy.URDF.load(str(URDF_PATH), load_meshes=False)
    visual_files = [
        visual.geometry.mesh.filename
        for link in urdf.link_map.values()
        for visual in link.visuals
        if visual.geometry.mesh is not None
    ]
    assert visual_files == [f"meshes/visual/{stem}.dae" for stem in EXPECTED_VISUAL_STEMS]


def test_collision_stl_mesh_extents_match_link_offsets():
    """Each STL mesh is in meters and matches our URDF child joint offset within a 7 cm cap."""
    trimesh = pytest.importorskip("trimesh", reason="trimesh not installed")
    root = ET.parse(URDF_PATH).getroot()
    joint_offsets = {
        joint.attrib["name"]: _parse_xyz(joint.find("origin").attrib["xyz"])
        for joint in root.findall("joint")
    }

    checks = [
        ("upperarm", joint_offsets["elbow_joint"][2], 2),
        ("forearm", joint_offsets["wrist_1_joint"][2], 2),
        ("wrist1", joint_offsets["wrist_2_joint"][1], 1),
        ("wrist2", joint_offsets["wrist_3_joint"][2], 2),
        ("wrist3", joint_offsets["ee_fixed_joint"][1], 1),
    ]
    for stem, expected_offset, axis in checks:
        mesh = trimesh.load_mesh(MESHES_DIR / "collision" / f"{stem}.stl")
        bounds = np.asarray(mesh.bounds, dtype=float)
        extent_pos = float(bounds[1, axis])
        # The link's shell reaches its next joint (5 mm slack for the flange face) and caps it
        # with at most 7 cm of housing beyond: catches mm-vs-m units and a swapped axis.
        assert -0.005 <= extent_pos - expected_offset <= 0.07, (
            f"{stem} axis {axis} extent {extent_pos:.4f} vs offset {expected_offset:.4f}"
        )


def test_visual_dae_and_collision_stl_frames_agree():
    """Visual DAE and collision STL meshes share identical bounds (<= 1 mm) in our frames."""
    trimesh = pytest.importorskip("trimesh", reason="trimesh not installed")
    pytest.importorskip("collada", reason="pycollada not installed")

    for stem in EXPECTED_VISUAL_STEMS:
        stl = trimesh.load_mesh(MESHES_DIR / "collision" / f"{stem}.stl")
        dae = trimesh.load(MESHES_DIR / "visual" / f"{stem}.dae", force="mesh")
        assert np.max(np.abs(np.asarray(stl.bounds) - np.asarray(dae.bounds))) <= 0.001


# Universal Robots' ROS 2 description (robots/ur5/meshes/NOTICE, commit 0eb1a86): the ur5
# config/ur5/default_kinematics.yaml joint origins, and config/ur5/visual_parameters.yaml mesh_offset
# per link, both as (xyz, rpy). Its base_link_inertia sits on base_link with rpy (0, 0, pi) (urdf/ur_macro.xacro)
# and every revolute axis is z.
_UPSTREAM_JOINTS = (
    ((0.0, 0.0, 0.089159), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.570796327, 0.0, 0.0)),
    ((-0.425, 0.0, 0.0), (0.0, 0.0, 0.0)),
    ((-0.39225, 0.0, 0.10915), (0.0, 0.0, 0.0)),
    ((0.0, -0.09465, -1.941303950897609e-11), (1.570796327, 0.0, 0.0)),
    ((0.0, 0.0823, -1.688001216681175e-11), (1.570796326589793, np.pi, np.pi)),
)
_UPSTREAM_MESH_OFFSETS = (
    ((0.0, 0.0, 0.0), (0.0, 0.0, np.pi)),
    ((0.0, 0.0, 0.0), (0.0, 0.0, np.pi)),
    ((0.0, 0.0, 0.13585), (np.pi / 2, 0.0, -np.pi / 2)),
    ((0.0, 0.0, 0.0165), (np.pi / 2, 0.0, -np.pi / 2)),
    ((0.0, 0.0, -0.093), (np.pi / 2, 0.0, 0.0)),
    ((0.0, 0.0, -0.095), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, -0.0818), (np.pi / 2, 0.0, 0.0)),
)


def _transform(xyz, rpy) -> np.ndarray:
    """URDF <origin>: translate by xyz, rotate by fixed-axis roll, pitch, yaw (R = Rz Ry Rx)."""
    roll, pitch, yaw = rpy
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch),
                              np.cos(yaw), np.sin(yaw))
    T = np.eye(4)
    T[:3, :3] = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    T[:3, 3] = xyz
    return T


def _rotation(axis, angle: float) -> np.ndarray:
    """Rotation by angle about a unit axis (Rodrigues), as a 4x4 transform."""
    k = np.asarray(axis, dtype=float)
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * K @ K
    return T


def _our_mesh_poses(q: np.ndarray) -> list[np.ndarray]:
    """World pose of each of the 7 visual meshes in ur5.urdf (identity visual origins, checked above)."""
    root = ET.parse(URDF_PATH).getroot()
    revolute = [j for j in root.findall("joint") if j.attrib["type"] == "revolute"]
    T = np.eye(4)
    poses = [T.copy()]
    for joint, angle in zip(revolute, q):
        origin = joint.find("origin")
        T = T @ _transform(_parse_xyz(origin.attrib["xyz"]), _parse_xyz(origin.attrib["rpy"]))
        T = T @ _rotation(_parse_xyz(joint.find("axis").attrib["xyz"]), angle)
        poses.append(T.copy())
    return poses


def _upstream_mesh_poses(q: np.ndarray) -> list[np.ndarray]:
    """World pose of the same 7 meshes in Universal Robots' own description, with its mesh offsets."""
    T = _transform((0.0, 0.0, 0.0), (0.0, 0.0, np.pi))  # base_link -> base_link_inertia
    link_frames = [T.copy()]
    for (xyz, rpy), angle in zip(_UPSTREAM_JOINTS, q):
        T = T @ _transform(xyz, rpy) @ _rotation((0.0, 0.0, 1.0), angle)
        link_frames.append(T.copy())
    return [frame @ _transform(*offset) for frame, offset in zip(link_frames, _UPSTREAM_MESH_OFFSETS)]


def test_mesh_frames_match_upstream_ur_description():
    """Identity mesh origins in our classic frames place each mesh where UR's own description does.

    Orientation agrees to rounding. Position agrees within 3 mm: base to wrist 1 exactly, the
    forearm 0.35 mm off (upstream's own rounded mesh_offset), the wrists up to 2.2 mm off because our
    lateral wrist offset is 0.1108 m against the real d4 = 0.10915 m. That kinematic difference
    is kept on purpose so FK, IK, capsules and fixtures stay unchanged.
    """
    rng = np.random.default_rng(67)
    configs = [np.zeros(6)] + [rng.uniform(-np.pi, np.pi, 6) for _ in range(50)]
    for q in configs:
        ours, upstream = _our_mesh_poses(q), _upstream_mesh_poses(q)
        assert len(ours) == len(upstream) == len(EXPECTED_VISUAL_STEMS)
        for stem, T_ours, T_up in zip(EXPECTED_VISUAL_STEMS, ours, upstream):
            np.testing.assert_allclose(T_ours[:3, :3], T_up[:3, :3], atol=1e-6, err_msg=stem)
            gap = float(np.linalg.norm(T_ours[:3, 3] - T_up[:3, 3]))
            assert gap <= 0.003, f"{stem} mesh {gap * 1000:.2f} mm from upstream at q={q}"
            if stem in ("base", "shoulder", "upperarm", "wrist1"):
                assert gap <= 1e-6, f"{stem} mesh {gap * 1000:.4f} mm from upstream at q={q}"


# ---------------------------------------------------------------------------
# #86: the capsules must enclose Universal Robots' own collision meshes
# ---------------------------------------------------------------------------

LINK_MESHES = {"base_link": "base", "shoulder_link": "shoulder", "upper_arm_link": "upperarm",
               "forearm_link": "forearm", "wrist_1_link": "wrist1", "wrist_2_link": "wrist2",
               "wrist_3_link": "wrist3"}


def _read_binary_stl(path):
    """Triangles ``(N, 3, 3)`` of a binary STL: 80-byte header, uint32 count, 50 bytes each."""
    raw = Path(path).read_bytes()
    count = int(np.frombuffer(raw, np.uint32, 1, 80)[0])
    record = np.dtype([("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    return np.frombuffer(raw, record, count, 84)["vertices"].astype(float)


def _segment_distances(points, start, end):
    direction = end - start
    t = np.clip((points - start) @ direction / max(direction @ direction, 1e-300), 0.0, 1.0)
    return np.linalg.norm(points - (start + t[:, None] * direction), axis=1)


def test_checker_capsules_are_the_chain_that_link_positions_reports():
    """The checker reads capsules from capsule_segments(q), the coverage test below from
    link_positions(q): pin them together, so the test can't pass on different geometry."""
    robot = UR5RobotModel()
    for q in np.random.default_rng(86).uniform(*robot.joint_limits(), size=(50, 6)):
        points = robot.link_positions(q)
        starts, ends = robot.capsule_segments(q)
        np.testing.assert_array_equal(starts[: len(points) - 1], points[:-1])
        np.testing.assert_array_equal(ends[: len(points) - 1], points[1:])
        assert len(starts) == len(points) - 1 + len(robot.housings[1])


def test_every_collision_mesh_point_lies_inside_its_links_capsules():
    """Each link's collision STL (every vertex, face centre and edge midpoint) is inside the
    capsules rigidly attached to that link: its chain capsules, the end balls its neighbours'
    capsules put on its joints, and its joint housings. Checked in the zero pose; the capsules
    move with their links, so it then holds in every configuration. A capsule set that misses
    part of the real arm reports some contacts as free (#86)."""
    robot = UR5RobotModel()
    q = np.zeros(6)
    frames = robot.kinematics.link_transforms(q)
    points = robot.link_positions(q)
    radii = robot.link_radii
    starts, ends = robot.capsule_segments(q)
    housing_links, housing_radii = robot.housings
    link_numbers = {name: i for i, name in enumerate(frames)}
    for name, stem in LINK_MESHES.items():
        triangles = _read_binary_stl(MESHES_DIR / "collision" / f"{stem}.stl")
        local = np.vstack([triangles.reshape(-1, 3), triangles.mean(axis=1)]
                          + [(triangles[:, i] + triangles[:, (i + 1) % 3]) / 2 for i in range(3)])
        world = local @ frames[name][:3, :3].T + frames[name][:3, 3]
        link = link_numbers[name]
        gap = np.full(len(world), np.inf)
        for k, owner in enumerate(UR5RobotModel.CAPSULE_LINKS):
            if owner == link:                                   # the link's own chain capsules
                gap = np.minimum(gap, _segment_distances(world, points[k], points[k + 1]) - radii[k])
            elif abs(owner - link) == 1:                        # a neighbour's ball on a shared joint
                for end in (points[k], points[k + 1]):
                    if any(np.allclose(end, points[j]) or np.allclose(end, points[j + 1])
                           for j, o in enumerate(UR5RobotModel.CAPSULE_LINKS) if o == link):
                        gap = np.minimum(gap, np.linalg.norm(world - end, axis=1) - radii[k])
        for h, owner in enumerate(housing_links):
            if owner == link:
                gap = np.minimum(gap, _segment_distances(world, starts[8 + h], ends[8 + h]) - housing_radii[h])
        assert gap.max() <= 0.0, f"{name}: mesh sticks out of its capsules by {gap.max() * 1000:.2f} mm"
