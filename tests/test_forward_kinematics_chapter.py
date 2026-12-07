"""Verify Chapter 02 (Forward Kinematics & Jacobian) doc, notebook code, and invariants."""

import ast
import json
from pathlib import Path

import numpy as np
import pytest

from core.kinematics.urdf_kinematics import _axis_rotation, _rpy_to_matrix, _transform
from core.robot_model import UR5RobotModel

ROOT = Path(__file__).resolve().parents[1]
NOTEBOOK_PATH = ROOT / "notebooks" / "02_forward_kinematics.ipynb"
DOC_PATH = ROOT / "docs" / "02_forward_kinematics.md"


@pytest.fixture(scope="module")
def fk_chapter():
    """Extract the top-level helper functions taught in notebook 02."""
    notebook = json.loads(NOTEBOOK_PATH.read_text())
    namespace = {
        "np": np,
        "_axis_rotation": _axis_rotation,
        "_rpy_to_matrix": _rpy_to_matrix,
        "_transform": _transform,
    }
    for cell in notebook["cells"]:
        if cell["cell_type"] != "code":
            continue
        source = "".join(cell["source"])
        if not source.lstrip().startswith("def "):
            continue
        tree = ast.parse(source)
        defs = [node for node in tree.body if isinstance(node, ast.FunctionDef)]
        if defs:
            exec(compile(ast.Module(body=defs, type_ignores=[]), str(NOTEBOOK_PATH), "exec"), namespace)
    return namespace


def _finite_diff_jacobian(kinematics, q, eps=1e-7):
    R0 = kinematics.forward_kinematics(q)[:3, :3]
    J_fd = np.zeros((6, len(kinematics.joints)))
    for i in range(len(kinematics.joints)):
        dq = np.zeros_like(q, dtype=float)
        dq[i] = eps
        Tp = kinematics.forward_kinematics(q + dq)
        Tm = kinematics.forward_kinematics(q - dq)
        J_fd[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * eps)
        skew = ((Tp[:3, :3] - Tm[:3, :3]) / (2 * eps)) @ R0.T
        J_fd[3:, i] = [skew[2, 1], skew[0, 2], skew[1, 0]]
    return J_fd


def test_manual_urdf_chain_matches_robot_fk(fk_chapter):
    robot = UR5RobotModel()
    manual_fk = fk_chapter["manual_fk"]
    lower, upper = robot.joint_limits()
    for q in np.random.default_rng(20).uniform(lower, upper, size=(20, 6)):
        np.testing.assert_allclose(manual_fk(robot.kinematics, q), robot.fk(q), atol=1e-13, rtol=0)


def test_geometric_jacobian_matches_finite_differences(fk_chapter):
    robot = UR5RobotModel()
    jacobian = fk_chapter["geometric_jacobian"]
    lower, upper = robot.joint_limits()
    for q in np.random.default_rng(21).uniform(lower, upper, size=(20, 6)):
        J = jacobian(robot.kinematics, q)
        J_fd = _finite_diff_jacobian(robot.kinematics, q)
        assert J.shape == (6, 6)
        np.testing.assert_allclose(J, J_fd, atol=1e-7, rtol=0)


def test_healthy_configuration_has_full_rank_and_positive_manipulability(fk_chapter):
    robot = UR5RobotModel()
    q_folded = np.array([0.5, -1.0, 1.5, -0.7, 0.8, 0.2])
    J = fk_chapter["geometric_jacobian"](robot.kinematics, q_folded)
    sigma = np.linalg.svd(J, compute_uv=False)
    assert sigma[-1] > 0.1
    assert fk_chapter["manipulability"](J) > 0.01


@pytest.mark.parametrize(
    "kind,q",
    [
        ("wrist_zero", np.array([0.5, -1.0, 1.5, -0.7, 0.0, 0.2])),
        ("wrist_pi", np.array([0.5, -1.0, 1.5, -0.7, np.pi, 0.2])),
        ("elbow_zero", np.array([0.5, -1.0, 0.0, -0.7, 0.8, 0.2])),
        ("elbow_pi", np.array([0.5, -1.0, np.pi, -0.7, 0.8, 0.2])),
    ],
)
def test_wrist_and_elbow_singularities_lose_rank(fk_chapter, kind, q):
    robot = UR5RobotModel()
    J = fk_chapter["geometric_jacobian"](robot.kinematics, q)
    U, sigma, _ = np.linalg.svd(J)
    assert sigma[-1] < 1e-10, f"{kind} should be singular"
    assert fk_chapter["manipulability"](J) < 1e-10
    if kind.startswith("wrist"):
        # Wrist singularity aligns wrist_1 and wrist_3; lost angular velocity is
        # orthogonal to wrist_1, wrist_2, and wrist_3.
        frames = robot.kinematics.link_transforms(q)
        for idx in (3, 4, 5):
            joint = robot.kinematics.joints[idx]
            axis_world = frames[joint.child][:3, :3] @ np.asarray(joint.axis)
            assert abs(float(axis_world @ U[3:, -1])) < 1e-10
    else:
        # Elbow singularity loses a translational reach direction.
        assert np.linalg.norm(U[:3, -1]) > 0.9


def test_shoulder_cylinder_singularity_loses_rank(fk_chapter):
    robot = UR5RobotModel()
    q_shoulder = fk_chapter["shoulder_singular_config"](robot.kinematics)
    J = fk_chapter["geometric_jacobian"](robot.kinematics, q_shoulder)
    sigma = np.linalg.svd(J, compute_uv=False)
    assert sigma[-1] < 1e-10
    assert fk_chapter["manipulability"](J) < 1e-10


def test_damped_least_squares_bounds_velocity_near_wrist_singularity(fk_chapter):
    robot = UR5RobotModel()
    q_near = np.array([0.5, -1.0, 1.5, -0.7, 1e-4, 0.2])
    J = fk_chapter["geometric_jacobian"](robot.kinematics, q_near)
    U, _, _ = np.linalg.svd(J)
    twist = 0.05 * U[:, -1]

    qdot_undamped = np.linalg.solve(J, twist)
    qdot_dls = fk_chapter["damped_least_squares"](J, twist, damping=0.05)

    assert np.linalg.norm(qdot_undamped) > 500.0
    assert np.linalg.norm(qdot_dls) <= 0.05 / (2 * 0.05) + 1e-9
    assert float(twist @ (J @ qdot_dls)) > 0.0


def test_doc_links_to_notebook_and_adjacent_chapters():
    text = DOC_PATH.read_text()
    assert "../notebooks/02_forward_kinematics.ipynb" in text
    assert "figures/02_fk_jacobian.png" in text
    assert "01_configuration_space.md" in text
    assert "03_ik_vs_planning.md" in text
    assert "python -m exercises check 02" in text
    assert "OPW" not in text
    assert "PyBullet" not in text
