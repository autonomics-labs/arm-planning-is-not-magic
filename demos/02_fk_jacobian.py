"""Chapter 02 demo: UR5 forward kinematics, geometric Jacobian, and wrist singularity.

Sweeps joint 5 (``wrist_2_joint``) from ``+1.2`` rad through ``0.0`` rad to ``-1.2`` rad,
printing Yoshikawa's manipulability index ``w(q) = |det J(q)|`` and animating the
collapse of the wrist angular-velocity ellipse at ``q5 = 0`` (where ``wrist_1`` and
``wrist_3`` axes align and ``J`` drops from rank 6 to rank 5).

Usage:
    python demos/02_fk_jacobian.py             # interactive animation window
    python demos/02_fk_jacobian.py --headless  # non-interactive CI/verification run
"""

from __future__ import annotations

import argparse
import os
import sys

import matplotlib

if "--headless" in sys.argv or os.environ.get("HEADLESS"):
    matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from core.kinematics import URDFKinematics

BASE_Q = np.array([0.35, -1.10, 1.35, -0.70, 0.0, 0.20], dtype=float)


def geometric_jacobian(kinematics: URDFKinematics, q: np.ndarray) -> np.ndarray:
    """Compute the 6x6 world-frame geometric Jacobian ``[J_v; J_w]`` at ``ee_link``."""
    frames = kinematics.link_transforms(q)
    p_ee = frames["ee_link"][:3, 3]
    jac = np.zeros((6, len(kinematics.joints)), dtype=float)
    for i, joint in enumerate(kinematics.joints):
        transform = frames[joint.child]
        axis_world = transform[:3, :3] @ np.asarray(joint.axis, dtype=float)
        jac[:3, i] = np.cross(axis_world, p_ee - transform[:3, 3])
        jac[3:, i] = axis_world
    return jac


def manipulability(jac: np.ndarray) -> float:
    """Return Yoshikawa manipulability ``prod(svd(J)) = sqrt(det(J @ J.T))``."""
    singular_values = np.linalg.svd(jac, compute_uv=False)
    return float(np.prod(singular_values))


def wrist_singular_values(jac: np.ndarray) -> np.ndarray:
    """Return singular values of the 3x3 wrist angular sub-Jacobian ``J[3:, 3:6]``."""
    return np.linalg.svd(jac[3:, 3:6], compute_uv=False)


def velocity_ellipse_points(
    sigma_major: float,
    sigma_minor: float,
    n_points: int = 96,
) -> np.ndarray:
    """Return ``(n_points, 2)`` coordinates of an axis-aligned 2D velocity ellipse."""
    theta = np.linspace(0.0, 2.0 * np.pi, n_points)
    return np.column_stack((sigma_major * np.cos(theta), sigma_minor * np.sin(theta)))


def sweep_wrist_singularity(
    kinematics: URDFKinematics,
    n_frames: int = 37,
    q5_limit: float = 1.2,
) -> list[dict[str, np.ndarray | float]]:
    """Precompute configurations, link positions, Jacobians, and manipulability across ``q5``."""
    if n_frames < 3:
        raise ValueError("n_frames must be at least 3")
    q5_values = np.linspace(q5_limit, -q5_limit, n_frames)
    records: list[dict[str, np.ndarray | float]] = []
    for q5 in q5_values:
        q = BASE_Q.copy()
        q[4] = float(q5)
        jac = geometric_jacobian(kinematics, q)
        s_full = np.linalg.svd(jac, compute_uv=False)
        u_wrist, s_wrist, _ = np.linalg.svd(jac[3:, 3:6], full_matrices=True)
        records.append(
            {
                "q": q,
                "q5": float(q5),
                "positions": kinematics.link_positions(q),
                "jac": jac,
                "w": float(np.prod(s_full)),
                "sigma_min": float(s_full[-1]),
                "wrist_sigmas": s_wrist,
                "wrist_u": u_wrist,
            }
        )
    return records


def _format_row(rec: dict[str, np.ndarray | float]) -> str:
    q5 = float(rec["q5"])
    w_val = float(rec["w"])
    s_min = float(rec["sigma_min"])
    s_wrist_min = float(np.asarray(rec["wrist_sigmas"])[-1])
    tag = "  <-- SINGULARITY (rank loss)" if abs(q5) < 1e-6 else ""
    return f"{q5:+8.3f} | {w_val:11.6f} | {s_min:13.6f} | {s_wrist_min:15.6f}{tag}"


def run_demo(n_frames: int = 37, headless: bool = False, save_path: str | None = None) -> None:
    """Run the UR5 wrist-singularity animation or headless verification sweep."""
    kinematics = URDFKinematics()
    records = sweep_wrist_singularity(kinematics, n_frames=n_frames)

    print("UR5 wrist-singularity sweep (joint 5: +1.2 -> 0.0 -> -1.2 rad)")
    print("q5 (rad) |  w(q)=|detJ| | sigma_min(J)  | sigma_min(J_w)")
    print("-" * 62)

    q5_arr = np.array([float(r["q5"]) for r in records])
    w_arr = np.array([float(r["w"]) for r in records])
    smin_arr = np.array([float(r["sigma_min"]) for r in records])

    fig = plt.figure(figsize=(13.5, 4.5))
    ax_arm = fig.add_subplot(1, 3, 1, projection="3d")
    ax_ellipse = fig.add_subplot(1, 3, 2)
    ax_metrics = fig.add_subplot(1, 3, 3)

    # Panel 1: 3D UR5 skeleton + EE wrist ellipse loop
    first_pos = np.asarray(records[0]["positions"])
    (arm_line,) = ax_arm.plot(
        first_pos[:, 0], first_pos[:, 1], first_pos[:, 2], "-o", lw=2.5, ms=5, color="#1f77b4"
    )
    (ee_loop,) = ax_arm.plot([], [], [], lw=2.0, color="#d62728", label="wrist ellipse")
    ax_arm.set_xlim(-0.55, 0.75)
    ax_arm.set_ylim(-0.65, 0.65)
    ax_arm.set_zlim(0.0, 1.0)
    ax_arm.set_xlabel("X (m)")
    ax_arm.set_ylabel("Y (m)")
    ax_arm.set_zlabel("Z (m)")
    ax_arm.set_title("UR5 Kinematics")

    # Panel 2: 2D wrist angular-velocity ellipse collapse in (u_max, u_min) plane
    ref_sigmas = np.asarray(records[0]["wrist_sigmas"])
    ref_xy = velocity_ellipse_points(float(ref_sigmas[0]), float(ref_sigmas[-1]))
    ax_ellipse.plot(ref_xy[:, 0], ref_xy[:, 1], "--", color="#999999", lw=1.2, label="initial")
    (ellipse_line,) = ax_ellipse.plot([], [], lw=2.5, color="#d62728", label="live")
    ax_ellipse.set_xlim(-1.6, 1.6)
    ax_ellipse.set_ylim(-1.6, 1.6)
    ax_ellipse.set_aspect("equal", adjustable="box")
    ax_ellipse.grid(True, alpha=0.3)
    ax_ellipse.set_xlabel(r"$\sigma_1 u_1$ (rad/s)")
    ax_ellipse.set_ylabel(r"$\sigma_3 u_3$ (rad/s)")
    status_text = ax_ellipse.text(
        0.04, 0.92, "", transform=ax_ellipse.transAxes, fontsize=9, va="top"
    )
    ax_ellipse.legend(loc="lower right", fontsize=8)
    ax_ellipse.set_title("Wrist Velocity Ellipse")

    # Panel 3: Manipulability & sigma_min trace across q5
    ax_metrics.plot(q5_arr, w_arr, color="#1f77b4", lw=2.0, label="w(q)")
    ax_metrics.plot(q5_arr, smin_arr, color="#ff7f0e", lw=2.0, ls="--", label=r"$\sigma_{\min}(J)$")
    (marker_w,) = ax_metrics.plot([q5_arr[0]], [w_arr[0]], "o", color="#1f77b4")
    (marker_s,) = ax_metrics.plot([q5_arr[0]], [smin_arr[0]], "o", color="#ff7f0e")
    ax_metrics.axvline(0.0, color="#d62728", ls=":", lw=1.2)
    ax_metrics.invert_xaxis()
    ax_metrics.grid(True, alpha=0.3)
    ax_metrics.set_xlabel("q5 wrist_2 angle (rad)")
    ax_metrics.set_ylabel("manipulability / sigma_min")
    ax_metrics.legend(loc="upper right", fontsize=8)
    ax_metrics.set_title("Manipulability vs q5")

    fig.tight_layout()

    def update(frame_idx: int):
        rec = records[frame_idx]
        pos = np.asarray(rec["positions"])
        q5 = float(rec["q5"])
        s_wrist = np.asarray(rec["wrist_sigmas"])
        u_wrist = np.asarray(rec["wrist_u"])

        arm_line.set_data(pos[:, 0], pos[:, 1])
        arm_line.set_3d_properties(pos[:, 2])

        ell_2d = velocity_ellipse_points(float(s_wrist[0]), float(s_wrist[-1]))
        ell_3d = pos[-1] + 0.16 * (
            np.outer(ell_2d[:, 0], u_wrist[:, 0]) + np.outer(ell_2d[:, 1], u_wrist[:, 2])
        )
        ee_loop.set_data(ell_3d[:, 0], ell_3d[:, 1])
        ee_loop.set_3d_properties(ell_3d[:, 2])

        ellipse_line.set_data(ell_2d[:, 0], ell_2d[:, 1])
        ellipse_line.set_color("#b91c1c" if abs(q5) < 1e-6 else "#d62728")
        status_text.set_text(
            f"q5={q5:+.2f} rad\nw={float(rec['w']):.4f}\nsigma3={float(s_wrist[-1]):.4f}"
        )

        marker_w.set_data([q5], [float(rec["w"])])
        marker_s.set_data([q5], [float(rec["sigma_min"])])
        return arm_line, ee_loop, ellipse_line, marker_w, marker_s, status_text

    if headless:
        singularity_idx = int(np.argmin(np.abs(q5_arr)))
        for idx in range(len(records)):
            print(_format_row(records[idx]))
        # Draw start and singularity frames so artist geometry is verified headless.
        for idx in (0, singularity_idx, len(records) - 1):
            update(idx)
            fig.canvas.draw()
        if save_path:
            update(singularity_idx)
            fig.savefig(save_path, dpi=120)
        plt.close(fig)
        return

    from matplotlib.animation import FuncAnimation

    for rec in records:
        print(_format_row(rec))

    anim = FuncAnimation(fig, update, frames=len(records), interval=70, blit=False, repeat=True)
    if save_path:
        anim.save(save_path, fps=15)
    plt.show()
    plt.close(fig)


def main(argv: list[str] | None = None) -> None:
    """CLI entry point for the UR5 FK and Jacobian singularity demo."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run without opening a display window (for CI/testing).",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=37,
        help="Number of sweep steps between +1.2 and -1.2 rad (odd hits q5=0).",
    )
    parser.add_argument(
        "--save",
        type=str,
        default=None,
        help="Optional output image/animation path.",
    )
    args = parser.parse_args(argv)
    headless = bool(args.headless or os.environ.get("HEADLESS"))
    run_demo(n_frames=args.frames, headless=headless, save_path=args.save)


if __name__ == "__main__":
    main()
