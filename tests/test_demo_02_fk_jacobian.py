"""Tests for demos/02_fk_jacobian.py: UR5 geometric Jacobian and wrist singularity."""

from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

from core.kinematics import URDFKinematics

REPO_ROOT = Path(__file__).resolve().parents[1]
DEMO_PATH = REPO_ROOT / "demos" / "02_fk_jacobian.py"


def _load_demo():
    os.environ.setdefault("HEADLESS", "1")
    os.environ.setdefault("MPLBACKEND", "Agg")
    spec = importlib.util.spec_from_file_location("demo_02_fk_jacobian", DEMO_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_geometric_jacobian_matches_finite_differences():
    demo = _load_demo()
    kin = URDFKinematics()
    q = np.array([0.4, -0.9, 1.1, -0.5, 0.85, -0.3])
    jac = demo.geometric_jacobian(kin, q)

    eps = 1e-6
    t0 = kin.forward_kinematics(q)
    r0 = t0[:3, :3]
    jac_fd = np.zeros_like(jac)
    for i in range(len(q)):
        dq = np.zeros_like(q)
        dq[i] = eps
        tp = kin.forward_kinematics(q + dq)
        tm = kin.forward_kinematics(q - dq)
        jac_fd[:3, i] = (tp[:3, 3] - tm[:3, 3]) / (2.0 * eps)
        dr = (tp[:3, :3] - tm[:3, :3]) / (2.0 * eps)
        skew = dr @ r0.T
        jac_fd[3:, i] = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])

    np.testing.assert_allclose(jac, jac_fd, atol=1e-6)


def test_wrist_singularity_collapses_manipulability_and_velocity_ellipse():
    demo = _load_demo()
    kin = URDFKinematics()
    records = demo.sweep_wrist_singularity(kin, n_frames=15, q5_limit=1.2)

    mid = records[len(records) // 2]
    assert abs(float(mid["q5"])) < 1e-12
    assert float(mid["w"]) < 1e-10
    assert float(mid["sigma_min"]) < 1e-10
    assert float(np.asarray(mid["wrist_sigmas"])[-1]) < 1e-10

    for edge in (records[0], records[-1]):
        assert float(edge["w"]) > 0.01
        assert float(edge["sigma_min"]) > 0.1
        assert float(np.asarray(edge["wrist_sigmas"])[-1]) > 0.5

    collapsed = demo.velocity_ellipse_points(
        float(np.asarray(mid["wrist_sigmas"])[0]),
        float(np.asarray(mid["wrist_sigmas"])[-1]),
    )
    assert np.max(np.abs(collapsed[:, 0])) > 1.0
    assert np.max(np.abs(collapsed[:, 1])) < 1e-10


def test_demo_02_headless_cli_runs_and_prints_singularity():
    env = dict(os.environ, HEADLESS="1", MPLBACKEND="Agg")
    proc = subprocess.run(
        [sys.executable, str(DEMO_PATH), "--headless", "--frames", "15"],
        cwd=REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=True,
        timeout=30,
    )
    assert "w(q)=|detJ|" in proc.stdout
    assert "SINGULARITY" in proc.stdout
