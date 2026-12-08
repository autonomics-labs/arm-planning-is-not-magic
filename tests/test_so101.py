"""The SO-101 (#157): a 5-joint arm of another shape, loaded from its URDF, with numerical IK and fitted capsules."""

import re
from pathlib import Path

import numpy as np
import pytest

from core.collision_manager import ShapeCollisionManager
from core.kinematics.numerical_ik import POSITION_AND_AXIS, NumericalIK
from core.kinematics.ur_kinematics import URKinematics
from core.pose_utils import IKSolver
from core.robot_model import OTHER_ARMS, ROBOTS, robot_model
from tools import fit_capsules

REPO_ROOT = Path(__file__).resolve().parents[1]
URDF, TIP = OTHER_ARMS["so101"]
UPSTREAM_COMMIT = "141aea7bcac2744d92998e30268c413202a56f96"


@pytest.fixture(scope="module")
def so101():
    robot = robot_model("so101")
    robot.set_collision_manager(ShapeCollisionManager(robot, []))
    return robot


@pytest.fixture(scope="module")
def ik(so101):
    return IKSolver(so101)


def random_configurations(robot, n, seed):
    return np.random.default_rng(seed).uniform(*robot.joint_limits(), (n, robot.dof()))


# --- Loading ---------------------------------------------------------------------------------------------------------

def test_the_chain_is_the_five_arm_joints_to_the_gripper_frame(so101):
    """The jaw is a side branch, so it is not a joint of the chain; the fixed gripper-frame joint becomes the tool."""
    kinematics = so101.kinematics
    assert [joint.name for joint in kinematics.joints] == [
        "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    assert list(kinematics.link_transforms(np.zeros(5))) == [
        "base_link", "shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", TIP]
    assert not kinematics.is_ur_layout and so101.dof() == 5
    lower, upper = so101.joint_limits()
    np.testing.assert_allclose(upper, [1.91986, 1.74533, 1.69, 1.65806, 2.84121])
    np.testing.assert_allclose(lower, [-1.91986, -1.74533, -1.69, -1.65806, -2.74385])


def test_fk_matches_an_independent_walk_of_the_urdf(so101):
    """The folded chain (fixed joints merged into origins) gives the same tool pose as composing every joint of
    the URDF in turn, with a plain Rodrigues rotation per revolute joint."""
    import xml.etree.ElementTree as ET

    from core.kinematics.urdf_kinematics import _origin

    root = ET.parse(URDF).getroot()
    parent = {j.find("child").get("link"): j for j in root.findall("joint")}
    path, link = [], TIP
    while link in parent:
        path.append(parent[link])
        link = parent[link].find("parent").get("link")
    for q in random_configurations(so101, 20, seed=1):
        T, i = np.eye(4), 0
        for joint in reversed(path):
            T = T @ _origin(joint.find("origin"))
            if joint.get("type") == "revolute":
                axis = np.array([float(v) for v in joint.find("axis").get("xyz").split()])
                K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                R = np.eye(4)
                R[:3, :3] = np.eye(3) + np.sin(q[i]) * K + (1 - np.cos(q[i])) * K @ K
                T, i = T @ R, i + 1
        np.testing.assert_allclose(so101.fk(q), T, atol=1e-12)


def test_jacobian_matches_finite_differences(so101):
    for q in random_configurations(so101, 5, seed=2):
        J, h = so101.kinematics.jacobian(q), 1e-6
        for i in range(5):
            dq = np.zeros(5)
            dq[i] = h
            A, B = so101.fk(q + dq), so101.fk(q - dq)
            np.testing.assert_allclose(J[:3, i], (A[:3, 3] - B[:3, 3]) / (2 * h), atol=1e-8)
            W = (A[:3, :3] - B[:3, :3]) / (2 * h) @ so101.fk(q)[:3, :3].T
            np.testing.assert_allclose(J[3:, i], [W[2, 1], W[0, 2], W[1, 0]], atol=1e-8)


def test_a_wrong_tip_link_names_the_links():
    with pytest.raises(ValueError, match="gripper_frame_link"):
        robot_model("so101").kinematics.__class__(URDF, "no_such_link")


# --- Numerical IK ----------------------------------------------------------------------------------------------------

def test_ik_solver_picks_numerical_ik_for_the_so101_and_the_exact_one_for_every_ur(so101):
    assert isinstance(IKSolver(so101).ik_solver, NumericalIK)
    assert IKSolver(so101).ik_solver.task == POSITION_AND_AXIS     # 5 joints: position and the approach axis
    for name in ROBOTS:
        assert type(IKSolver(robot_model(name)).ik_solver) is URKinematics


@pytest.mark.parametrize("name", ROBOTS)
def test_ur_ik_is_unchanged_by_the_dispatch(name):
    """IKSolver on a UR arm returns exactly what the closed-form solver gives, as before #157."""
    robot = robot_model(name)
    exact = URKinematics(robot.kinematics)
    lower, upper = robot.joint_limits()
    for q in random_configurations(robot, 10, seed=3):
        pose = robot.fk(q)
        candidates = exact.inverse_kinematics(pose)
        candidates = candidates[np.all((candidates >= lower) & (candidates <= upper), axis=1)]
        best = candidates[np.argsort(np.sum((candidates - q) ** 2, axis=1), kind="stable")][0]
        np.testing.assert_array_equal(IKSolver(robot).solve(pose, reference_q=q), best)


def assert_reaches(robot, q, pose):
    tool = robot.fk(q)
    assert np.linalg.norm(tool[:3, 3] - pose[:3, 3]) <= 1e-5                 # 10 micrometres
    assert np.arccos(np.clip(tool[:3, 2] @ pose[:3, 2], -1, 1)) <= 1e-4     # the approach axis, 0.1 mrad
    lower, upper = robot.joint_limits()
    assert np.all((q >= lower) & (q <= upper))


def test_fk_ik_fk_round_trip_from_a_nearby_seed(so101, ik):
    """How planning calls it (a reference configuration): every target is found, near the reference.

    Not always at the configuration the target came from: wrist_roll turns about the approach axis itself, and the
    tool is only 7.9 mm off that axis, so the roll is only weakly pinned by the task (measured: up to 0.04 rad)."""
    for q in random_configurations(so101, 30, seed=4):
        pose = so101.fk(q)
        solution = ik.solve(pose, reference_q=np.clip(q + 0.05, *so101.joint_limits()))
        assert solution is not None
        assert_reaches(so101, solution, pose)
        assert np.abs(solution - q).max() < 0.1


def test_fk_ik_fk_round_trip_without_a_seed(so101, ik):
    """From the fixed starts alone, most targets are found (94 % of 200 when measured), each one exactly. Numerical
    IK can miss a reachable target (near a corner of the joint limits, mostly): unlike URKinematics, an empty answer
    isn't a proof."""
    targets = [so101.fk(q) for q in random_configurations(so101, 30, seed=5)]
    found = 0
    for pose in targets:
        solutions = ik.ik_solver.inverse_kinematics(pose)
        found += len(solutions) > 0
        for q in solutions:
            assert_reaches(so101, q, pose)
    assert found >= 26


def test_several_solutions_are_distinct(so101, ik):
    """Many targets have more than one solution (elbow up and down, wrist flipped); each is returned once."""
    counts = []
    for q in random_configurations(so101, 10, seed=4):
        solutions = ik.ik_solver.inverse_kinematics(so101.fk(q))
        counts.append(len(solutions))
        for a in range(len(solutions)):
            for b in range(a):
                assert np.abs(solutions[a] - solutions[b]).max() > 1e-3
    assert max(counts) >= 3


@pytest.mark.parametrize("position", [[1.0, 0.0, 0.2], [0.0, 0.0, 0.9], [-0.6, 0.3, 0.0]])
def test_an_unreachable_target_gives_no_solution(ik, position):
    """The arm reaches about 0.4 m from the shoulder: these are well outside."""
    pose = np.eye(4)
    pose[:3, 3] = position
    assert ik.ik_solver.inverse_kinematics(pose).shape == (0, 5)
    assert ik.solve(pose) is None


@pytest.mark.parametrize("joint, angle", [(0, 2.8), (0, -2.8), (1, 2.3), (2, 2.4)])
def test_a_target_only_reachable_past_a_joint_limit_gives_no_solution(so101, ik, joint, angle):
    """FK of a configuration with one joint past its limit: no configuration inside the limits reaches it."""
    q = np.zeros(5)
    q[joint] = angle
    assert ik.ik_solver.inverse_kinematics(so101.fk(q)).shape == (0, 5)


def test_solutions_stay_inside_the_limits_near_them(so101, ik):
    lower, upper = so101.joint_limits()
    for q in (upper - 0.02, lower + 0.02, np.where(np.arange(5) % 2, upper, lower) * 0.95):
        pose = so101.fk(q)
        solution = ik.solve(pose, reference_q=q)
        assert solution is not None
        assert_reaches(so101, solution, pose)


def test_a_malformed_pose_raises(ik):
    with pytest.raises(ValueError):
        ik.ik_solver.inverse_kinematics(np.eye(3))


# --- Capsules --------------------------------------------------------------------------------------------------------

def test_every_mesh_point_lies_inside_its_links_capsules(so101):
    """#86's check, for the SO-101: every vertex, face centre and edge midpoint of every mesh rigidly attached to a
    link (the jaw, at angle 0, counts for the gripper) is inside that link's capsules, read the way the checker
    reads them (capsule_segments, link_radii). Zero misses, on the decimated meshes shipped here; the full upstream
    ones were checked when the capsules were fitted (2,792,188 points, robots/so101/NOTICE)."""
    q = np.zeros(5)
    frames = so101.kinematics.link_transforms(q)
    points = np.asarray(so101.link_positions(q))
    starts, ends = so101.capsule_segments(q)
    np.testing.assert_array_equal(starts, points[:-1])                       # no housings: the chain is all of it
    names = list(frames)[:max(so101.CAPSULE_LINKS) + 1]
    world = fit_capsules.chain_meshes(URDF, names)
    assert sorted(world) == sorted(names)
    for link, name in enumerate(names):
        gap = fit_capsules.uncovered(world[name], fit_capsules.link_capsules(points, so101.link_radii, [], link,
                                                                            so101.CAPSULE_LINKS))
        assert gap.max() <= 0.0, f"{name}: mesh sticks out of its capsules by {gap.max() * 1000:.2f} mm"


def test_the_capsules_are_the_fit_of_the_full_upstream_meshes(so101):
    """The committed capsules are tools/fit_capsules.py's fit of the full upstream meshes (322,564 triangles; recipe
    and numbers in robots/so101/NOTICE), not of the decimated ones shipped here, which would fit the upper arm 1 mm
    thinner than the real arm needs."""
    np.testing.assert_allclose(so101.link_radii * 1000, [72, 72, 62, 62, 55, 55, 53, 53, 54, 54, 39, 39],
                               rtol=0, atol=1e-3)
    assert len(so101.housings[0]) == 0


def test_write_refuses_the_committed_urdf():
    with pytest.raises(SystemExit):
        fit_capsules.main([str(URDF), "--tip", TIP, "--write"])


def test_skipped_self_collision_pairs_overlap_in_every_pose(so101):
    """The checker skips capsule pairs on the same or neighbouring links, and pairs overlapping in the zero pose (as
    MoveIt's Setup Assistant disables "Adjacent" and "Default" pairs). The latter sit either side of the short
    shoulder and wrist brackets, and overlap in every sampled pose: skipping them hides nothing."""
    from core.collision_manager import segment_segment_distance

    links, radii = so101.CAPSULE_LINKS, so101.link_radii
    checked = set(so101._collision_manager.self_collision_pairs)
    skipped = [(i, j) for i in range(len(links)) for j in range(i + 1, len(links))
               if abs(links[i] - links[j]) >= 2 and (i, j) not in checked]
    assert skipped == [(0, 4), (1, 4), (6, 10), (7, 10)]
    for q in random_configurations(so101, 300, seed=6):
        starts, ends = so101.capsule_segments(q)
        for i, j in skipped:
            assert segment_segment_distance(starts[i], ends[i], starts[j], ends[j]) <= radii[i] + radii[j]


@pytest.mark.parametrize("q, what", [([0.0, 1.2, 1.5, 1.2, 0.0], "self"),     # folded back over the base
                                     ([0.0, 1.0, 1.2, 0.8, 0.0], "floor")])  # gripper below the table
def test_the_zero_pose_is_free_and_these_are_not(so101, q, what):
    manager = so101._collision_manager
    assert not so101.in_collision(np.zeros(5))
    manager.clear_log()
    assert so101.in_collision(np.array(q))
    assert manager.get_collision_log()[-1]["shape_type"] == what


def test_so101_is_not_offered_to_the_ur_demos():
    """The demos' scenes and the closed-form IK are built for a UR arm: ROBOTS (their --robot choices) stays UR."""
    assert "so101" not in ROBOTS and robot_model("SO101").kinematics.urdf_path == URDF.resolve()


# --- The files and their licence -------------------------------------------------------------------------------------

def test_shipped_with_licence_notice_and_pinned_source():
    folder = URDF.parent
    assert "Apache License" in (folder / "LICENSE").read_text() and "Version 2.0" in (folder / "LICENSE").read_text()
    notice = (folder / "NOTICE").read_text()
    assert UPSTREAM_COMMIT in notice and "TheRobotStudio/SO-ARM100" in notice and "Apache-2.0" in notice
    assert UPSTREAM_COMMIT in URDF.read_text().split("-->")[0]
    meshes = set(re.findall(r'filename="assets/([^"]+)"', URDF.read_text()))
    assert len(meshes) == 13 and all((folder / "assets" / mesh).is_file() for mesh in meshes)
    assert (folder / "__init__.py").exists()


def test_the_shipped_meshes_are_the_small_decimated_ones():
    """Like the UR e-series' collision meshes (about 0.4 MB each arm), not the 16 MB upstream originals."""
    stls = sorted((URDF.parent / "assets").glob("*.stl"))
    assert len(stls) == 13 and sum(stl.stat().st_size for stl in stls) <= 1_000_000
    for stl in stls:
        assert stl.read_bytes()[:80].startswith(b"SO-ARM100@141aea7 ")   # the decimation's header, naming the source
    assert "vertex clustering" in (URDF.parent / "NOTICE").read_text()


def test_packaged_with_its_urdf_licence_and_notice():
    pyproject = (REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert '"robots/so101/LICENSE"' in re.search(r"^license-files = \[(.*?)\]", pyproject, re.M | re.S).group(1)
    assert "Apache-2.0" in re.search(r'^license = "(.*?)"', pyproject, re.M).group(1)
    data = re.search(r'^"robots\.so101" = \[(.*?)\]', pyproject, re.M | re.S).group(1)
    assert '"*.urdf"' in data and '"LICENSE"' in data and '"NOTICE"' in data
