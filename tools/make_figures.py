#!/usr/bin/env python3
"""
Regenerate all course figures deterministically from the real repository code.

Usage:
    python tools/make_figures.py             # write PNGs to docs/figures/
    python tools/make_figures.py --check     # exit non-zero if any figure is missing or drifted
    python tools/make_figures.py --only 01 05

The README's gallery shows three figures at 400 px. It uses 800 px, 256-color thumbnails of them (GALLERY, in
docs/assets/gallery/), written from the figures here, so the home page stays within its byte budget; the chapters keep
the full-size figures. --check also fails when a thumbnail isn't the thumbnail of its committed figure.
"""

import argparse
import hashlib
import importlib.util
import os
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Tuple

# Ensure repo root is importable when invoked as `python tools/make_figures.py`.
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

os.environ.setdefault("MPLCONFIGDIR", tempfile.gettempdir())

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from core.collision_manager import Box, ShapeCollisionManager, Sphere  # noqa: E402
from core.kinematics.ur_kinematics import URKinematics  # noqa: E402
from core.path_smoothing import shortcut_smoothing, smooth_path  # noqa: E402
from core.robot_model import UR5RobotModel  # noqa: E402
from core.state_space import JointStateSpace  # noqa: E402
from parameterization.ruckig_parameterization import RuckigTimeParameterizer  # noqa: E402
from parameterization.toppra_parameterization import ToppraTimeParameterizer  # noqa: E402
from planners.scratch import prm, rrt, rrt_connect, rrt_star  # noqa: E402
from tools.export_fixtures import Planar2LinkRobot, cspace_scenes  # noqa: E402

DEFAULT_OUT_DIR = ROOT / "docs" / "figures"
GALLERY_DIR = ROOT / "docs" / "assets" / "gallery"
GALLERY = ("01", "05", "08")   # the figures the README's gallery shows (at 400 px wide)
GALLERY_WIDTH = 800            # 2x the shown width: sharp on high-density screens
SAVEFIG_KW = {
    "dpi": 150,
    "bbox_inches": "tight",
    "facecolor": "white",
    "metadata": {"Software": "arm-planning-is-not-magic"},
}

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9.5,
    "axes.titlesize": 10.5,
    "axes.labelsize": 9.5,
    "axes.spines.top": False,
    "axes.spines.right": False,
})


def _seg_circle_grid(ax1: np.ndarray, ay1: np.ndarray, ax2: np.ndarray, ay2: np.ndarray, cx: float, cy: float, r: float) -> np.ndarray:
    """Vectorized segment-to-circle intersection mask over a 2D C-space grid."""
    dx, dy = ax2 - ax1, ay2 - ay1
    denom = dx * dx + dy * dy
    t = np.clip(((cx - ax1) * dx + (cy - ay1) * dy) / denom, 0.0, 1.0)
    dist2 = (ax1 + t * dx - cx) ** 2 + (ay1 + t * dy - cy) ** 2
    return dist2 <= r * r


def _cspace_obstacle_grid(robot: Planar2LinkRobot, n: int = 200) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    t1 = np.linspace(-np.pi, np.pi, n)
    t2 = np.linspace(-np.pi, np.pi, n)
    T1, T2 = np.meshgrid(t1, t2)
    zero = np.zeros_like(T1)
    ex, ey = robot.l1 * np.cos(T1), robot.l1 * np.sin(T1)
    wx, wy = ex + robot.l2 * np.cos(T1 + T2), ey + robot.l2 * np.sin(T1 + T2)

    occ = np.zeros_like(T1, dtype=bool)
    for cx, cy, r in robot.obstacles:
        occ |= _seg_circle_grid(zero, zero, ex, ey, cx, cy, r)
        occ |= _seg_circle_grid(ex, ey, wx, wy, cx, cy, r)
    return T1, T2, occ


PI_TICKS = [-np.pi, -np.pi / 2, 0.0, np.pi / 2, np.pi]
PI_LABELS = [r"$-\pi$", r"$-\pi/2$", "0", r"$\pi/2$", r"$\pi$"]
C_OBS_FILL, C_OBS_EDGE = "#d62728", "#b2182b"
WRAP_LABEL = "band continues on the\nopposite edge: " + r"$-\pi$ and $\pi$" + "\nare the same angle"


def _runs(flags: np.ndarray) -> List[Tuple[int, int]]:
    """(first, last) index of each run of True in a 1-D boolean array."""
    padded = np.concatenate([[False], flags, [False]]).astype(int)
    starts, ends = np.flatnonzero(np.diff(padded) == 1), np.flatnonzero(np.diff(padded) == -1) - 1
    return list(zip(starts, ends))


def _cspace_axes(ax: plt.Axes, T1: np.ndarray, T2: np.ndarray, occ: np.ndarray, alpha: float = 0.25) -> None:
    """Draw C_obs on a [-pi, pi]^2 joint-angle square, ticked in fractions of pi, and mark where it wraps.

    The joints turn freely, so -pi and +pi are the same angle (chapter 01, section 4: a torus). A band that runs off
    one edge comes back on the opposite one, which looks like a stray sliver unless it is marked. The grid includes both
    -pi and +pi, so an edge cell is occupied exactly when its twin on the opposite edge is: each run of them gets a
    matching pair of arrowheads, pointing the way the band continues (off the right edge, back in on the left)."""
    ax.contourf(T1, T2, occ.astype(float), levels=[0.5, 1.5], colors=[C_OBS_FILL], alpha=alpha)
    ax.contour(T1, T2, occ.astype(float), levels=[0.5], colors=[C_OBS_EDGE], linewidths=1.0)
    t1, t2 = T1[0], T2[:, 0]
    style = dict(color=C_OBS_EDGE, mec="white", mew=0.8, ms=8, clip_on=False, zorder=7, ls="none")
    for first, last in _runs(occ[:, 0] & occ[:, -1]):              # crosses theta1 = +-pi
        y = 0.5 * (t2[first] + t2[last])
        ax.plot([-np.pi, np.pi], [y, y], marker=">", **style)
    for first, last in _runs(occ[0, :] & occ[-1, :]):              # crosses theta2 = +-pi
        x = 0.5 * (t1[first] + t1[last])
        ax.plot([x, x], [-np.pi, np.pi], marker="^", **style)
    ax.set_xlim(-np.pi, np.pi)
    ax.set_ylim(-np.pi, np.pi)
    ax.set_xticks(PI_TICKS, PI_LABELS)
    ax.set_yticks(PI_TICKS, PI_LABELS)


def _sparse_3d_ticks(ax) -> None:
    """At most 5 ticks on a 3D plot's x and y axes: at the corner where they meet, more labels overlap."""
    from matplotlib.ticker import MaxNLocator

    ax.xaxis.set_major_locator(MaxNLocator(5, steps=[1, 2, 5, 10]))
    ax.yaxis.set_major_locator(MaxNLocator(5, steps=[1, 2, 5, 10]))


def _wrap_handle() -> plt.Line2D:
    """The legend entry for _cspace_axes' arrowheads."""
    return plt.Line2D([], [], color=C_OBS_EDGE, marker=">", mec="white", mew=0.8, ms=8, ls="none", label=WRAP_LABEL)


def _save(fig: plt.Figure, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, **SAVEFIG_KW)
    plt.close(fig)


# Chapters 05 and 06 plan around the same two disks as the ch06_two_disks fixture.
CH05_DISKS = [
    {"cx": 1.15, "cy": 0.75, "radius": 0.28},
    {"cx": -1.1, "cy": 0.85, "radius": 0.28},
]


# ---------------------------------------------------------------------------
# Figure builders (one per course concept)
# ---------------------------------------------------------------------------


def draw_01_cspace_twin(out_path: Path) -> None:
    """Ch 01: Workspace vs C-space twin with true link-based C-obstacles."""
    scene = cspace_scenes()["two_disks"]  # the same scene the chapter 01 widget uses
    robot = Planar2LinkRobot(scene["obstacles"])
    obstacles = robot.obstacles  # (cx, cy, radius)
    T1, T2, occ = _cspace_obstacle_grid(robot, n=220)

    q_free = np.array(scene["q_start"])
    q_hit = np.array(scene["q_goal"])  # forearm crosses first disk

    fig, (ax_w, ax_c) = plt.subplots(1, 2, figsize=(11.5, 4.8))

    # Left: Workspace
    theta = np.linspace(0, 2 * np.pi, 200)
    r_outer, r_inner = robot.l1 + robot.l2, abs(robot.l1 - robot.l2)
    ax_w.plot(r_outer * np.cos(theta), r_outer * np.sin(theta), "--", color="#888888", lw=1, label="Reach boundary")
    ax_w.plot(r_inner * np.cos(theta), r_inner * np.sin(theta), "--", color="#888888", lw=1)
    for cx, cy, r in obstacles:
        ax_w.add_patch(plt.Circle((cx, cy), r, color="#d62728", alpha=0.35, ec="#b2182b", lw=1.5))

    for q, color, label in ((q_free, "#1f77b4", "Free config"), (q_hit, "#d62728", "Colliding config (link hit)")):
        e, w = robot.link_points(q)
        pts = np.vstack([np.zeros(2), e, w])
        ax_w.plot(pts[:, 0], pts[:, 1], "-o", color=color, lw=3, ms=5, label=label)
    ax_w.scatter([0], [0], s=70, c="black", marker="s", zorder=5)
    ax_w.set_aspect("equal")
    ax_w.set_xlim(-2.0, 2.0)
    ax_w.set_ylim(-2.0, 2.0)
    ax_w.set_xlabel("x [m]")
    ax_w.set_ylabel("y [m]")
    ax_w.set_title("Workspace W: disks + 2-link arm")
    ax_w.legend(loc="lower left", fontsize=8)
    ax_w.grid(alpha=0.25)

    # Right: C-space
    _cspace_axes(ax_c, T1, T2, occ, alpha=0.35)
    ax_c.scatter([q_free[0]], [q_free[1]], c="#1f77b4", s=80, zorder=5, label="Free")
    ax_c.scatter([q_hit[0]], [q_hit[1]], c="#d62728", marker="X", s=95, zorder=5, label="In C-obs")
    ax_c.set_xlabel(r"$\theta_1$ [rad]")
    ax_c.set_ylabel(r"$\theta_2$ [rad]")
    ax_c.set_title(r"C-space $[-\pi, \pi]^2$: link-based $C_{obs}$")
    handles, _ = ax_c.get_legend_handles_labels()
    ax_c.legend(handles=[*handles, _wrap_handle()], loc="center left", fontsize=8, framealpha=0.95)
    ax_c.grid(alpha=0.25)

    fig.suptitle("Same obstacle: simple disk in W, curved C-obstacle in C", fontweight="bold")
    fig.tight_layout()
    _save(fig, out_path)


def _load_demo_02():
    """Load demos/02_fk_jacobian.py, which owns the geometric Jacobian taught in chapter 02."""
    spec = importlib.util.spec_from_file_location("demo_02_fk_jacobian", ROOT / "demos" / "02_fk_jacobian.py")
    demo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(demo)
    return demo


def draw_02_fk_jacobian(out_path: Path) -> None:
    """Ch 02: UR5 8-frame vs 9-point skeleton + manipulability & DLS near q5=0."""
    demo_02 = _load_demo_02()
    robot = UR5RobotModel()
    kin = robot.kinematics
    q_pose = np.array([0.4, -1.05, 1.35, -1.25, -1.45, 0.2])
    pts9 = robot.link_positions(q_pose)
    frames8 = kin.link_transforms(q_pose)

    fig = plt.figure(figsize=(11.8, 5.0))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax3d.plot(
        pts9[:, 0], pts9[:, 1], pts9[:, 2],
        "-o", color="#1f77b4", lw=2.5, ms=5.5, label="9-point collision skeleton",
    )
    frame_pts = np.array([T[:3, 3] for T in frames8.values()])
    ax3d.scatter(
        frame_pts[:, 0], frame_pts[:, 1], frame_pts[:, 2],
        c="#ff7f0e", ec="black", s=45, zorder=6, label="8 URDF frames",
    )
    # Draw small RGB XYZ triads at base, elbow, wrist_3, ee_link
    triad_scale = 0.08
    for fname in ("base_link", "forearm_link", "wrist_3_link", "ee_link"):
        T = frames8[fname]
        o = T[:3, 3]
        R = T[:3, :3]
        for col_idx, c in enumerate(("#d62728", "#2ca02c", "#1f77b4")):
            v = R[:, col_idx] * triad_scale
            ax3d.plot([o[0], o[0] + v[0]], [o[1], o[1] + v[1]], [o[2], o[2] + v[2]], color=c, lw=1.6)
    ax3d.scatter([pts9[3, 0]], [pts9[3, 1]], [pts9[3, 2]], c="#d62728", marker="^", s=70, zorder=7, label="upper_arm_end (9th pt)")
    ax3d.text(frame_pts[-1, 0] + 0.05, frame_pts[-1, 1] + 0.02, frame_pts[-1, 2] - 0.09, "ee_link", fontsize=8.5)
    ax3d.set_xlabel("X [m]")
    ax3d.set_ylabel("Y [m]")
    ax3d.set_zlabel("Z [m]")
    ax3d.set_xlim(-0.3, 0.7)
    ax3d.set_ylim(-0.3, 0.7)
    ax3d.set_zlim(0.0, 0.7)
    ax3d.view_init(elev=24, azim=-52)
    ax3d.set_title("UR5 chain: 8 URDF frames vs 9 skeleton points")
    ax3d.legend(loc="upper left", fontsize=7.5)

    # Right: Sweep q5 across wrist singularity (q5 = 0) comparing w(q) and DLS vs exact J^-1
    q5_vals = np.linspace(-np.pi, np.pi, 361)
    q_sweep = np.tile(np.array([0.4, -1.05, 1.15, -1.25, 0.0, 0.2]), (len(q5_vals), 1))
    q_sweep[:, 4] = q5_vals
    v_unit = np.array([0.0, 0.0, 0.0, 0.15, 0.15, 0.0])  # twist coupling singular wrist direction

    manip = np.zeros_like(q5_vals)
    qdot_exact = np.zeros_like(q5_vals)
    qdot_dls = np.zeros_like(q5_vals)
    lam = 0.08
    for k, q in enumerate(q_sweep):
        J = demo_02.geometric_jacobian(kin, q)
        manip[k] = demo_02.manipulability(J)
        # Exact least-squares inverse blows up near q5=0 (cap only for y-axis plotting)
        try:
            qdot_exact[k] = float(np.linalg.norm(np.linalg.solve(J, v_unit)))
        except np.linalg.LinAlgError:
            qdot_exact[k] = np.nan
        dq_dls = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), v_unit)
        qdot_dls[k] = float(np.linalg.norm(dq_dls))

    ax_m = fig.add_subplot(1, 2, 2)
    ax_m.plot(q5_vals, manip, color="#1f77b4", lw=2.2, label=r"Manipulability $w(q)$ [left]")
    ax_m.axvline(0.0, color="#666666", ls=":", lw=1.0)
    ax_m.text(0.14, 1.12 * manip.max(), r"wrist singularity ($q_5 = 0$ or $\pm\pi$: $w = 0$)", fontsize=8,
              color="#333333", va="top")
    ax_m.set_xlabel(r"Wrist-2 joint angle $q_5$ [rad]")
    ax_m.set_ylabel(r"Yoshikawa $w(q) = \prod \sigma_i$", color="#1f77b4")
    ax_m.tick_params(axis="y", labelcolor="#1f77b4")
    ax_m.set_xlim(-np.pi, np.pi)
    ax_m.set_ylim(-0.005, 0.132)
    ax_m.set_xticks([-np.pi, -np.pi / 2, 0.0, np.pi / 2, np.pi])
    ax_m.set_xticklabels([r"$-\pi$", r"$-\pi/2$", "0", r"$\pi/2$", r"$\pi$"])
    ax_m.grid(alpha=0.25)

    ax_v = ax_m.twinx()
    ax_v.plot(q5_vals, np.minimum(qdot_exact, 4.2), "--", color="#d62728", lw=1.7, label=r"Exact $J^{-1}\mathcal{V}$ (blows up)")
    ax_v.plot(q5_vals, qdot_dls, "-", color="#2ca02c", lw=2.0, label=rf"DLS ($\lambda={lam}$)")
    ax_v.set_ylabel(r"Joint speed $\|\dot{q}\|_2$ [rad/s]", color="#d62728")
    ax_v.tick_params(axis="y", labelcolor="#d62728")
    ax_v.set_ylim(0.0, 4.6)
    ax_v.set_title(r"Wrist singularity at $q_5=0$: $w(q)\to 0$ & DLS bound")

    lines1, labels1 = ax_m.get_legend_handles_labels()
    lines2, labels2 = ax_v.get_legend_handles_labels()
    ax_m.legend(lines1 + lines2, labels1 + labels2, loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=3,
                fontsize=8, frameon=False)

    fig.tight_layout()
    _save(fig, out_path)


def draw_03_ik_branches(out_path: Path) -> None:
    """Ch 03: Up to 8 exact closed-form UR5 IK branches for one target pose."""
    robot = UR5RobotModel()
    q_seed = np.array([0.35, -1.1, 1.15, -1.25, -1.55, 0.2])
    T_target = robot.fk(q_seed)
    solutions = URKinematics(robot.kinematics).inverse_kinematics(T_target)
    max_err = max(float(np.linalg.norm(robot.fk(q)[:3, 3] - T_target[:3, 3])) for q in solutions)

    fig = plt.figure(figsize=(11.8, 5.0))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    colors = plt.cm.tab10(np.linspace(0, 0.8, len(solutions)))

    for idx, (q, col) in enumerate(zip(solutions, colors)):
        pts = robot.link_positions(q)
        ax3d.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color=col, lw=2, ms=3.5, alpha=0.85, label=f"Branch {idx + 1}")

    ee = T_target[:3, 3]
    ax3d.scatter([ee[0]], [ee[1]], [ee[2]], c="gold", ec="black", marker="*", s=220, zorder=10, label="Target EE")
    _sparse_3d_ticks(ax3d)
    ax3d.set_xlabel("X [m]")
    ax3d.set_ylabel("Y [m]")
    ax3d.set_zlabel("Z [m]")
    ax3d.set_title(f"{len(solutions)} exact UR5 IK branches (max FK err = {max_err:.1e} m)")
    ax3d.legend(loc="upper left", fontsize=7.5, ncol=2)

    ax_bar = fig.add_subplot(1, 2, 2)
    im = ax_bar.imshow(solutions, aspect="auto", cmap="RdBu_r", vmin=-np.pi, vmax=np.pi)
    ax_bar.set_xticks(range(6))
    ax_bar.set_xticklabels([f"q{i + 1}" for i in range(6)])
    ax_bar.set_yticks(range(len(solutions)))
    ax_bar.set_yticklabels([f"Branch {i + 1}" for i in range(len(solutions))])
    ax_bar.set_title("Joint angles [rad] per IK branch")
    fig.colorbar(im, ax=ax_bar, fraction=0.046, pad=0.04, label="Angle [rad]")

    fig.tight_layout()
    _save(fig, out_path)


def draw_04_collision_capsules(out_path: Path) -> None:
    """Ch 04: UR5 capsule chain geometry + per-capsule obstacle clearance."""
    robot = UR5RobotModel()
    box = Box(np.array([0.36, 0.18, 0.34]), np.array([0.18, 0.14, 0.24]))
    sphere = Sphere(np.array([0.05, 0.42, 0.50]), radius=0.08)
    cm = ShapeCollisionManager(robot, shapes=[box, sphere])

    q = np.array([0.35, -1.15, 1.35, -1.45, -1.57, 0.0])
    pts = robot.link_positions(q)
    radii = robot.link_radii
    p1, p2 = pts[:-1], pts[1:]

    # Exact minimum distance from each capsule axis to the obstacle set
    d_box = Box.segment_distances([box], p1, p2)[0]
    d_sph = Sphere.segment_distances([sphere], p1, p2)[0]
    clearances = np.minimum(d_box, d_sph) - radii

    fig = plt.figure(figsize=(11.8, 5.0))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")

    # Draw capsule rings along each URDF link segment
    u = np.linspace(0, 2 * np.pi, 14)

    def draw_capsule(a, b, r, col, fracs=(0.15, 0.5, 0.85)):
        seg = b - a
        length = np.linalg.norm(seg)
        ax3d.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], "-o", color=col, lw=3, ms=4)
        ez = seg / length if length > 1e-8 else np.array([0.0, 1.0, 0.0])   # a ball: any ring will do
        ref = np.array([1.0, 0.0, 0.0]) if abs(ez[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        ex = np.cross(ez, ref)
        ex /= np.linalg.norm(ex)
        ey = np.cross(ez, ex)
        for frac in fracs:
            center = a + frac * seg
            ring = center[:, None] + r * (np.outer(ex, np.cos(u)) + np.outer(ey, np.sin(u)))
            ax3d.plot(ring[0], ring[1], ring[2], color=col, alpha=0.45, lw=1.0)

    for i in range(len(radii)):
        draw_capsule(p1[i], p2[i], radii[i], "#d62728" if clearances[i] <= 0.0 else "#1f77b4")
    # Joint housings (#86): short capsules fixed to a link where the real arm bulges out past the
    # chain (the elbow, the wrists). With the chain they enclose UR's collision mesh.
    starts, ends = robot.capsule_segments(q)
    for a, b, r in zip(starts[len(radii):], ends[len(radii):], robot.housings[1]):
        hit = min(Box.segment_distances([box], a[None], b[None])[0, 0],
                  Sphere.segment_distances([sphere], a[None], b[None])[0, 0]) <= r
        draw_capsule(a, b, r, "#d62728" if hit else "#ff7f0e", fracs=(0.5,))

    # Box wireframe
    hx, hy, hz = box.size / 2.0
    cx, cy, cz = box.center
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            ax3d.plot([cx + sx, cx + sx], [cy + sy, cy + sy], [cz - hz, cz + hz], color="#b2182b", lw=1.4)
    for sz in (-hz, hz):
        xs = [cx - hx, cx + hx, cx + hx, cx - hx, cx - hx]
        ys = [cy - hy, cy - hy, cy + hy, cy + hy, cy - hy]
        ax3d.plot(xs, ys, [cz + sz] * 5, color="#b2182b", lw=1.4)

    # Sphere wireframe
    phi, th = np.mgrid[0:np.pi:10j, 0:2 * np.pi:16j]
    ax3d.plot_wireframe(
        sphere.center[0] + sphere.radius * np.sin(phi) * np.cos(th),
        sphere.center[1] + sphere.radius * np.sin(phi) * np.sin(th),
        sphere.center[2] + sphere.radius * np.cos(phi),
        color="#2ca02c", alpha=0.35, lw=0.7,
    )
    ax3d.set_xlim(-0.2, 0.7)
    ax3d.set_ylim(-0.2, 0.7)
    ax3d.set_zlim(0.0, 0.8)
    ax3d.set_xlabel("X [m]")
    ax3d.set_ylabel("Y [m]")
    ax3d.set_zlabel("Z [m]")
    ax3d.set_title(f"UR5 capsule chain (in_collision={cm.in_collision(q)})")
    _sparse_3d_ticks(ax3d)
    from matplotlib.lines import Line2D
    ax3d.legend(handles=[Line2D([], [], color="#1f77b4", lw=3, label="chain capsule"),
                         Line2D([], [], color="#ff7f0e", lw=3, label="joint housing"),
                         Line2D([], [], color="#d62728", lw=3, label="in collision")],
                loc="upper left", fontsize=7)

    ax_c = fig.add_subplot(1, 2, 2)
    labels = ["Base", "Shoulder", "UpperArm", "Elbow", "Forearm", "Wrist1", "Wrist2", "Wrist3"]
    bar_cols = ["#d62728" if c <= 0.0 else "#1f77b4" for c in clearances]
    ax_c.barh(range(len(labels)), clearances, color=bar_cols, alpha=0.85)
    ax_c.axvline(0.0, color="black", lw=1.5, ls="--", label="Collision threshold (dist = radius)")
    ax_c.set_yticks(range(len(labels)))
    ax_c.set_yticklabels(labels)
    ax_c.set_xlabel("Clearance: segment_distance - link_radius [m]")
    ax_c.set_title("Per-capsule clearance against Box & Sphere")
    ax_c.legend(loc="lower right", fontsize=8)
    ax_c.grid(axis="x", alpha=0.25)

    fig.tight_layout()
    _save(fig, out_path)


def draw_05_sampling_planners(out_path: Path) -> None:
    """Ch 05: Compare RRT, RRT-Connect, RRT*, PRM from planners/scratch.py via on_event."""
    robot = Planar2LinkRobot(CH05_DISKS)
    space = JointStateSpace(robot)
    T1, T2, occ = _cspace_obstacle_grid(robot, n=180)

    q_start = np.array([-0.5, 0.2])
    q_goal = np.array([1.6, 0.2])
    assert not robot.in_collision(q_start) and not robot.in_collision(q_goal)

    specs = [
        ("RRT", rrt, dict(step_size=0.45, edge_step=0.05, seed=42, max_iters=1500)),
        ("RRT-Connect", rrt_connect, dict(step_size=0.45, edge_step=0.05, seed=42, max_iters=1500)),
        ("RRT*", rrt_star, dict(step_size=0.5, edge_step=0.05, rewire_radius=1.1, refine_iters=120, seed=42, max_iters=1500)),
        ("PRM (lazy)", prm, dict(n_samples=120, k_neighbors=10, edge_step=0.05, seed=42)),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(10.5, 8.8), sharex=True, sharey=True)
    for ax, (title, fn, kw) in zip(axes.flat, specs):
        extends, rewires = [], []

        def hook(kind, data):
            if kind == "extend":
                extends.append((data["q_from"], data["q_to"], data.get("tree", "start")))
            elif kind == "rewire":
                rewires.append((data["q_new_parent"], data["q_child"]))

        path, stats = fn(space, q_start, q_goal, on_event=hook, **kw)
        assert path is not None, f"{title} failed to solve 2-DOF figure scene"

        _cspace_axes(ax, T1, T2, occ)

        for a, b, tree_tag in extends:
            if np.allclose(a, b):
                ax.scatter([a[0]], [a[1]], c="#6baed6", s=10, alpha=0.8)
            else:
                col = "#ff7f0e" if tree_tag == "goal" else "#4c72b0"
                ax.plot([a[0], b[0]], [a[1], b[1]], color=col, lw=0.8, alpha=0.6)
        for a, b in rewires:
            ax.plot([a[0], b[0]], [a[1], b[1]], color="#2ca02c", lw=1.0, alpha=0.7)

        pts = np.vstack(path)
        ax.plot(pts[:, 0], pts[:, 1], "-o", color="#111111", lw=2.4, ms=3.5, zorder=5, label="Final path")
        ax.scatter([q_start[0]], [q_start[1]], c="#2ca02c", ec="black", s=90, zorder=6)
        ax.scatter([q_goal[0]], [q_goal[1]], c="#d62728", ec="black", marker="*", s=140, zorder=6)

        plen = sum(np.linalg.norm(path[i + 1] - path[i]) for i in range(len(path) - 1))
        ax.set_title(f"{title}: len={plen:.2f} rad | nodes={stats['nodes']} | checks={stats['collision_checks']}")
        ax.grid(alpha=0.2)

    for ax in axes[1]:
        ax.set_xlabel(r"$\theta_1$ [rad]")
    for ax in axes[:, 0]:
        ax.set_ylabel(r"$\theta_2$ [rad]")
    key = [
        plt.Line2D([], [], color="#2ca02c", marker="o", mec="black", ms=9, ls="none", label="start"),
        plt.Line2D([], [], color="#d62728", marker="*", mec="black", ms=12, ls="none", label="goal"),
        plt.Line2D([], [], color="#111111", marker="o", lw=2.4, ms=3.5, label="path found"),
        plt.Line2D([], [], color="#4c72b0", lw=1.2, label="tree edge (from the start)"),
        plt.Line2D([], [], color="#ff7f0e", lw=1.2, label="RRT-Connect: tree from the goal"),
        plt.Line2D([], [], color="#2ca02c", lw=1.2, label="RRT*: rewired edge"),
        plt.Line2D([], [], color="#6baed6", marker="o", ms=4, ls="none", label="PRM: sampled milestone"),
        plt.Rectangle((0, 0), 1, 1, fc=C_OBS_FILL, alpha=0.25, ec=C_OBS_EDGE, label=r"$C_{obs}$"),
        _wrap_handle(),
    ]
    fig.legend(handles=key, loc="lower center", ncol=5, fontsize=8.5, frameon=False, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle("From-scratch planners (planners/scratch.py) solving the 2-DOF C-space", fontweight="bold")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    _save(fig, out_path)


def draw_06_path_smoothing(out_path: Path) -> None:
    """Ch 06: Raw jagged RRT path vs shortcut vs collision-checked spline smoothing."""
    robot = Planar2LinkRobot(CH05_DISKS)
    space = JointStateSpace(robot)
    T1, T2, occ = _cspace_obstacle_grid(robot, n=180)

    q_start = np.array([-0.5, 0.2])
    q_goal = np.array([1.6, 0.2])
    raw, _ = rrt(space, q_start, q_goal, step_size=0.35, edge_step=0.05, goal_bias=0.05, seed=7)
    assert raw is not None

    # RandomState(n): the picks np.random.seed(n) gave, which the committed figures were drawn with.
    short = shortcut_smoothing(raw, robot.in_collision, max_iterations=80, step_size=0.05,
                               rng=np.random.RandomState(42))
    smooth = smooth_path(
        raw,
        collision_check=robot.in_collision,
        shortcut_iterations=80,
        spline_points=100,
        step_size=0.05,
        joint_limits=robot.joint_limits(),
        rng=np.random.RandomState(42),
    )

    def plen(p):
        arr = np.asarray(p)
        return float(np.linalg.norm(np.diff(arr, axis=0), axis=1).sum())

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.8))
    _cspace_axes(ax1, T1, T2, occ)
    raw_arr, short_arr, smooth_arr = np.vstack(raw), np.vstack(short), np.vstack(smooth)
    ax1.plot(raw_arr[:, 0], raw_arr[:, 1], "--o", color="#7f7f7f", lw=1.4, ms=3, label=f"Raw RRT ({len(raw)} wpts, {plen(raw):.2f} rad)")
    ax1.plot(short_arr[:, 0], short_arr[:, 1], "-s", color="#1f77b4", lw=2.0, ms=5, label=f"Shortcut ({len(short)} wpts, {plen(short):.2f} rad)")
    ax1.plot(smooth_arr[:, 0], smooth_arr[:, 1], "-", color="#e6550d", lw=2.5, label=f"smooth_path ({len(smooth)} pts, {plen(smooth):.2f} rad)")
    ax1.set_xlabel(r"$\theta_1$ [rad]")
    ax1.set_ylabel(r"$\theta_2$ [rad]")
    ax1.set_title("C-space geometry: zig-zag -> shortcut -> spline")
    handles, _ = ax1.get_legend_handles_labels()
    ax1.legend(handles=[*handles, _wrap_handle()], loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2,
               fontsize=8, frameon=False)
    ax1.grid(alpha=0.25)

    # Curvature = how sharply a path bends per radian travelled. A polyline only bends at its corners,
    # and there it bends by a finite angle over zero length: a kink, infinite curvature (to follow it
    # exactly the arm must stop). The spline spreads its turning over arc length, so its curvature is
    # finite. Measuring per radian, not per sample, keeps the curve independent of how densely it's sampled.
    def turns_deg(arr):
        segs = np.diff(arr, axis=0)
        dirs = segs / np.maximum(np.linalg.norm(segs, axis=1, keepdims=True), 1e-12)
        return np.degrees(np.arccos(np.clip((dirs[:-1] * dirs[1:]).sum(axis=1), -1.0, 1.0)))

    def arc_length(arr):
        return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(arr, axis=0), axis=1))])

    s_smooth, turn_smooth = arc_length(smooth_arr), turns_deg(smooth_arr)
    local_len = 0.5 * (np.diff(s_smooth)[:-1] + np.diff(s_smooth)[1:])   # path length around each sample
    curvature = turn_smooth / np.maximum(local_len, 1e-12)
    ax2.plot(s_smooth[1:-1], curvature, "-", color="#e6550d", lw=2.2)
    s_short, turn_short = arc_length(short_arr), turns_deg(short_arr)
    top = 1.35 * curvature.max()
    ax2.text(s_smooth[-1], 0.3 * top, f"smooth_path: finite curvature,\n{turn_smooth.sum():.0f} deg turned in total",
             ha="right", va="bottom", fontsize=8.5, color="#e6550d")
    for i, (s_corner, angle) in enumerate(zip(s_short[1:-1], turn_short)):
        ax2.axvline(s_corner, color="#1f77b4", lw=2.0)
        ax2.annotate(f"shortcut kink:\n{angle:.0f} deg in zero length", xy=(s_corner, top * 0.97), xytext=(6, -2),
                     textcoords="offset points", ha="left", va="top", fontsize=8, color="#1f77b4")
    ax2.set_ylim(0, top)
    ax2.set_xlabel("Arc length along the path [rad]")
    ax2.set_ylabel("Curvature [deg per rad travelled]")
    ax2.set_title("Shortcut corners are kinks; the spline spreads its turning out")
    ax2.grid(alpha=0.25)

    fig.tight_layout()
    _save(fig, out_path)


def _ur5_smoothed_path() -> Tuple[UR5RobotModel, List[np.ndarray]]:
    robot = UR5RobotModel()
    cm = ShapeCollisionManager(robot, shapes=[Sphere(np.array([0.25, 0.25, 0.50]), radius=0.10)])
    robot.set_collision_manager(cm)
    space = JointStateSpace(robot)
    q_start = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    q_goal = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    raw, _ = rrt_connect(space, q_start, q_goal, seed=7, timeout=5.0)
    assert raw is not None
    smoothed = smooth_path(raw, collision_check=robot.in_collision, shortcut_iterations=80, joint_limits=robot.joint_limits(),
                           rng=np.random.RandomState(42))
    return robot, smoothed


def draw_07_path_vs_trajectory(out_path: Path) -> None:
    """Ch 07: Same geometric path q(s), fast vs conservative time parameterizations q(t)."""
    _, path = _ur5_smoothed_path()
    path_arr = np.vstack(path)
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path_arr, axis=0), axis=1))])
    s_norm = arc / arc[-1]

    t_fast, q_fast = ToppraTimeParameterizer(np.ones(6) * 2.5, np.ones(6) * 3.0).compute(path)
    t_slow, q_slow = ToppraTimeParameterizer(np.ones(6) * 1.0, np.ones(6) * 1.2).compute(path)

    fig, (ax_p, ax_t) = plt.subplots(1, 2, figsize=(11.5, 4.5))
    for j, label in ((0, "Base q0"), (1, "Shoulder q1"), (2, "Elbow q2")):
        ax_p.plot(s_norm, path_arr[:, j], lw=2.2, label=label)
    ax_p.set_xlabel("Path progress s (dimensionless)")
    ax_p.set_ylabel("Joint angle [rad]")
    ax_p.set_title("1. Geometric Path q(s) — no clock")
    ax_p.legend(fontsize=8)
    ax_p.grid(alpha=0.25)

    ax_t.plot(t_fast, q_fast[:, 0], lw=2.3, color="#1f77b4", label=f"Fast timing ({t_fast[-1]:.2f} s)")
    ax_t.plot(t_slow, q_slow[:, 0], lw=2.3, ls="--", color="#e6550d", label=f"Conservative timing ({t_slow[-1]:.2f} s)")
    ax_t.set_xlabel("Time t [s]")
    ax_t.set_ylabel("Base joint q0 [rad]")
    ax_t.set_title("2. Timed Trajectories q(t) = q(s(t))")
    ax_t.legend(fontsize=8)
    ax_t.grid(alpha=0.25)

    fig.tight_layout()
    _save(fig, out_path)


def draw_08_toppra_phase(out_path: Path) -> None:
    """Ch 08: TOPP-RA s-sdot phase profile vs stop_at_waypoints + joint velocity limits."""
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot))
    # Piecewise cornered path where stop-at-waypoints vs smooth spline differs dramatically
    waypoints = [
        np.array([0.0, -1.5, 1.5, -1.5, -1.5, 0.0]),
        np.array([0.8, -1.0, 1.1, -1.3, -1.5, 0.2]),
        np.array([1.5, -1.4, 1.6, -1.5, -1.5, 0.0]),
    ]
    v_max = np.ones(6) * 2.0
    a_max = np.ones(6) * 3.0

    t_sm, q_sm = ToppraTimeParameterizer(v_max, a_max, n_samples=160, mode="smooth").compute(waypoints)
    t_st, q_st = ToppraTimeParameterizer(v_max, a_max, n_samples=160, mode="stop_at_waypoints").compute(waypoints)

    def s_and_sdot(t, q):
        ds = np.linalg.norm(np.diff(q, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(ds)])
        dt = np.diff(t)
        sdot = ds / np.maximum(dt, 1e-9)
        return 0.5 * (s[:-1] + s[1:]), sdot

    s_sm, sd_sm = s_and_sdot(t_sm, q_sm)
    s_st, sd_st = s_and_sdot(t_st, q_st)

    fig, (ax_ph, ax_vel) = plt.subplots(1, 2, figsize=(11.5, 4.6))
    ax_ph.plot(s_sm, sd_sm, lw=2.4, color="#1f77b4", label=f'mode="smooth" ({t_sm[-1]:.2f} s)')
    ax_ph.plot(s_st, sd_st, lw=2.0, ls="--", color="#d62728", label=f'mode="stop_at_waypoints" ({t_st[-1]:.2f} s)')
    ax_ph.set_xlabel("Arc length s [rad]")
    ax_ph.set_ylabel(r"Path speed $\dot{s}$ [rad/s]")
    ax_ph.set_title("Phase plane: smooth curves through corners vs full stops")
    ax_ph.legend(fontsize=8, loc="upper center")    # in the valley between the two peaks, clear of both curves
    ax_ph.grid(alpha=0.25)

    vel_sm = np.diff(q_sm, axis=0) / np.diff(t_sm)[:, None]
    t_mid = 0.5 * (t_sm[:-1] + t_sm[1:])
    for j, ls in zip(range(3), ("-", "--", "-.")):
        ax_vel.plot(t_mid, vel_sm[:, j], lw=1.8, ls=ls, label=f"Joint {j}")
    ax_vel.axhline(v_max[0], color="black", ls=":", lw=1.2, label="v_max")
    ax_vel.axhline(-v_max[0], color="black", ls=":", lw=1.2)
    ax_vel.set_ylim(-1.3 * v_max[0], 1.3 * v_max[0])               # room for the legend above the v_max line
    ax_vel.set_xlabel("Time [s]")
    ax_vel.set_ylabel("Joint velocity [rad/s]")
    ax_vel.set_title("Joint velocities stay under v_max: acceleration, not velocity, is the active limit")
    ax_vel.legend(fontsize=8, ncol=4, loc="upper right")
    ax_vel.grid(alpha=0.25)

    fig.tight_layout()
    _save(fig, out_path)


def draw_A2_lp_grid(out_path: Path) -> None:
    """A2: TOPP-RA's LPs bound the acceleration only at the gridpoints where they are solved (the widget's A2 preset).

    Real toppra (Seidel, collocation) on the widget's 2-joint arc path, v_max 3 and a_max 2 rad/s^2: 8 intervals
    (24 LPs) against 64 (192 LPs), the same numbers as web/fixtures/toppra.json and <toppra-phase-plane
    data-preset="appendixA2">.
    """
    from tools.export_fixtures import motion_between_gridpoints, topp_on_grid

    a_max = 2.0
    fig, (ax_ph, ax_acc) = plt.subplots(1, 2, figsize=(11.5, 4.4))
    for intervals, color, lw, dots in ((64, "#9a9a9a", 1.4, False), (8, "#0072b2", 2.2, True)):
        grid, _, sd = topp_on_grid([3.0, 3.0], [a_max, a_max], intervals)
        s, acc, start = motion_between_gridpoints(grid, sd)
        label = f"{intervals} intervals, {3 * intervals} LPs"
        ax_ph.plot(grid, sd, lw=lw, color=color, marker="o" if dots else None, ms=5, label=label)
        ax_acc.plot(s, acc[:, 1], lw=lw, color=color,
                    label=f"{label}: up to {np.abs(acc).max():.2f} rad/s$^2$")
        if dots:
            ax_acc.plot(s[start], acc[start, 1], "o", ms=5, color=color)
    ax_ph.set_xlabel("Path parameter s")
    ax_ph.set_ylabel(r"Path speed $\dot{s}$ [1/s]")
    ax_ph.set_title("Time-optimal path speed: one dot per gridpoint (3 LPs each)")
    ax_ph.legend(fontsize=8)
    ax_ph.grid(alpha=0.25)
    for sign in (1, -1):
        ax_acc.axhline(sign * a_max, color="black", ls="--", lw=1.2, label="a_max" if sign > 0 else None)
    ax_acc.set_xlabel("Path parameter s")
    ax_acc.set_ylabel(r"Joint 2 acceleration [rad/s$^2$]")
    ax_acc.set_title("Within a_max at the dots; between them, no LP looked")
    ax_acc.legend(fontsize=8, loc="lower left")
    ax_acc.grid(alpha=0.25)
    fig.tight_layout()
    _save(fig, out_path)


def draw_09_ruckig_vs_toppra(out_path: Path) -> None:
    """Ch 09: TOPP-RA (infinite-jerk steps) vs Ruckig (jerk-limited S-curve)."""
    # Sparse 3-waypoint path so Ruckig's per-segment jerk-limited S-curves compare cleanly.
    path = [
        np.array([0.0, -1.5, 1.5, -1.5, -1.5, 0.0]),
        np.array([0.8, -1.0, 1.1, -1.3, -1.5, 0.2]),
        np.array([1.5, -1.4, 1.6, -1.5, -1.5, 0.0]),
    ]
    v_max = np.ones(6) * 2.0
    a_max = np.ones(6) * 3.0
    j_max = np.ones(6) * 12.0

    t_top, q_top = ToppraTimeParameterizer(v_max, a_max, n_samples=250).compute(path)
    t_ruk, q_ruk, v_ruk, a_ruk = RuckigTimeParameterizer(v_max, a_max, j_max).compute(path, dt=0.005, derivatives=True)

    # Each difference belongs to the midpoint of its two samples and is divided by the time between them. Ruckig's
    # samples aren't evenly spaced (where a segment ends at a waypoint, its last step is shorter): differencing its
    # positions three times there drew a jerk spike above j_max that Ruckig never had. So Ruckig's velocity and
    # acceleration are its own, and only its jerk is a difference: of an acceleration that is linear between samples.
    def diff(times, values):
        return 0.5 * (times[1:] + times[:-1]), np.diff(values, axis=0) / np.diff(times)[:, None]

    tv, v = diff(t_top, q_top)
    ta, a = diff(tv, v)
    dt_t = (t_top, q_top, tv, v, ta, a, *diff(ta, a))
    dt_r = (t_ruk, q_ruk, t_ruk, v_ruk, t_ruk, a_ruk, *diff(t_ruk, a_ruk))
    assert np.abs(dt_r[7]).max() <= 1.001 * j_max[0], "Ruckig's jerk should stay within j_max"

    fig, axes = plt.subplots(4, 1, figsize=(9.5, 8.2), sharex=True)
    titles = ["Position [rad]", "Velocity [rad/s]", r"Acceleration [rad/s$^2$]", r"Jerk [rad/s$^3$]"]
    limits = [None, v_max[0], a_max[0], j_max[0]]

    for row, (ax, ylab, lim) in enumerate(zip(axes, titles, limits)):
        tx_t, val_t = dt_t[2 * row], dt_t[2 * row + 1][:, 0]
        tx_r, val_r = dt_r[2 * row], dt_r[2 * row + 1][:, 0]
        ax.plot(tx_t, val_t, "--", color="#1f77b4", lw=1.8, label=f"TOPP-RA ({t_top[-1]:.2f} s)")
        ax.plot(tx_r, val_r, "-", color="#e6550d", lw=2.0, label=f"Ruckig ({t_ruk[-1]:.2f} s)")
        if lim is not None:
            ax.axhline(lim, color="#555555", ls=":", lw=1.0)
            ax.axhline(-lim, color="#555555", ls=":", lw=1.0)
        if row == 3:
            ax.set_ylim(-j_max[0] * 1.6, j_max[0] * 1.6)
            ax.text(1.62, j_max[0] * 1.5, "TOPP-RA's jerk spikes run far off this scale", fontsize=8.5,
                    color="#1f77b4", va="top")
        ax.set_ylabel(ylab)
        ax.grid(alpha=0.25)

    axes[0].legend(loc="upper left", fontsize=8.5)
    axes[0].set_title("Base joint: TOPP-RA (minimal time) vs Ruckig (bounded jerk for smooth hardware motion)")
    axes[-1].set_xlabel("Time [s]")
    fig.tight_layout()
    _save(fig, out_path)


def draw_11_constrained_motion(out_path: Path) -> None:
    """Ch 11: joints race as a straight line nears the edge of reach, and a plain RRT-Connect path tips a cup."""
    from core.cartesian import cartesian_line, tilt_deg
    from planners.scratch import ScratchPlanner

    spec = importlib.util.spec_from_file_location("demo11", ROOT / "demos" / "11_constrained_motion.py")
    demo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(demo)

    # Left: the largest joint step per 5 mm along line D (solved with the step limit off, to show what lies past the
    # stop) and along line A, against the default limit.
    robot = UR5RobotModel(collision_manager=None)
    lines = {}
    for key in ("A: 40 cm sideways in front of the robot", "D: 50 cm straight out, toward the edge of reach"):
        path = cartesian_line(robot, *demo.LINES[key], demo.SEED_Q, max_joint_step=4.0).path
        distance = np.linalg.norm(np.diff([robot.fk(q)[:3, 3] for q in path], axis=0), axis=1).cumsum()
        lines[key[0]] = (distance, np.abs(np.diff(path, axis=0)).max(axis=1))
    stop = cartesian_line(robot, *demo.LINES["D: 50 cm straight out, toward the edge of reach"], demo.SEED_Q)

    # Right: the cup's tilt along a plain (unconstrained) RRT-Connect path around the wall.
    walled = demo.robot_with(demo.WALL)
    q_start, q_goal = demo.ik_near(walled, [0.45, 0.30, demo.HEIGHT]), demo.ik_near(walled, [0.45, -0.30, demo.HEIGHT])
    plain = ScratchPlanner(JointStateSpace(walled), "RRT-Connect", seed=1).plan(q_start, q_goal, timeout=10.0)
    tilt = np.array([tilt_deg(walled, q) for q in demo.dense(plain, per_segment=50)])

    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(11.5, 4.5))
    ax_l.semilogy(*lines["A"], lw=2.0, color="#2ca02c", label="line A: 40 cm sideways")
    ax_l.semilogy(*lines["D"], lw=2.0, color="#1f77b4", label="line D: 50 cm straight out")
    ax_l.axhline(0.05, color="black", ls=":", lw=1.2, label="max_joint_step = 0.05 rad")
    stopped_at = stop.fraction * 0.50
    ax_l.axvline(stopped_at, color="#d62728", ls="--", lw=1.2)
    ax_l.annotate(f"cartesian_line stops here ({stop.fraction:.0%}):\nthe elbow straightens, a singularity,\n"
                  "and the joints race", xy=(stopped_at, 0.05), xytext=(0.03, 0.4), fontsize=8.5, color="#d62728",
                  arrowprops={"arrowstyle": "->", "color": "#d62728"})
    ax_l.set_xlabel("Distance the tool has moved along the line [m]")
    ax_l.set_ylabel("Largest joint step per 5 mm [rad] (log)")
    ax_l.set_title("1. A straight line by IK every 5 mm: near the edge of reach")
    ax_l.legend(fontsize=8, loc="center left")
    ax_l.grid(alpha=0.25, which="both")

    progress = np.linspace(0.0, 1.0, len(tilt))
    ax_r.fill_between(progress, 0, 5, color="#2ca02c", alpha=0.25, label="allowed: within 5 deg of upright")
    ax_r.plot(progress, tilt, lw=2.0, color="#1f77b4", label=f"plain RRT-Connect (worst {tilt.max():.0f} deg)")
    ax_r.set_xlabel("Progress along the path")
    ax_r.set_ylabel("Cup tilt [deg]")
    ax_r.set_ylim(0, 180)
    ax_r.set_title("2. An unconstrained plan tips the cup")
    ax_r.legend(fontsize=8, loc="upper right")
    ax_r.grid(alpha=0.25)

    fig.tight_layout()
    _save(fig, out_path)


def draw_A1_chomp(out_path: Path) -> None:
    """Appendix A1: CHOMP vs RRT-Connect + smooth_path on demo 00's scene: clearance along each path, and how
    CHOMP's cost falls. Deterministic: CHOMP has no randomness, and the sampling planner and shortcuts are seeded."""
    from planners.chomp import ObstacleCost, chomp, densify, signed_distance

    demo00 = importlib.import_module("demos.00_start_here")
    robot = UR5RobotModel()
    checker = demo00.SCENE.apply_collision(robot)
    body = ObstacleCost(checker).body
    start, goal = demo00.Q_START, demo00.Q_GOAL
    raw, _ = rrt_connect(JointStateSpace(robot), start, goal, seed=1)
    smoothed = smooth_path(raw, collision_check=robot.in_collision, joint_limits=robot.joint_limits(),
                           rng=np.random.RandomState(0))
    from_line, polished = chomp(checker, start, goal), chomp(checker, start, goal, initial=smoothed)

    def clearance_cm(path):
        """Closest capsule-to-obstacle distance along the path, every 0.01 rad (the floor left out)."""
        points = body.locate(densify(path, 0.01))[0]
        d = signed_distance(points.reshape(-1, 3), checker.shapes)[0].reshape(points.shape[:2])
        return 100 * (d - body.radius).min(axis=1)

    def length(path):
        return float(np.linalg.norm(np.diff(np.asarray(path), axis=0), axis=1).sum())

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4))
    runs = [("straight line", np.array([start, goal]), "#9ca3af", "-"),
            ("RRT-Connect + smooth_path", np.array(smoothed), "#1f77b4", "-"),
            ("CHOMP from the straight line", from_line.path, "#d62728", "--"),
            ("RRT-Connect + smooth_path, then CHOMP", polished.path, "#2ca02c", "-")]
    for name, path, color, ls in runs:
        c = clearance_cm(path)
        ax1.plot(np.linspace(0, 1, len(c)), c, color=color, lw=2, ls=ls, label=f"{name} ({length(path):.2f} rad)")
    ax1.axhline(0, color="black", lw=1)
    ax1.axhline(5, color="black", lw=1, ls=":", label="CHOMP's 5 cm margin")
    ax1.set(xlabel="progress along the path", ylabel="closest capsule to an obstacle [cm]",
            title="Clearance along each path (demo 00's scene)")
    ax1.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.15), ncol=2, frameon=False)
    ax1.grid(alpha=0.25)
    for name, result, color, ls in [("from the straight line", from_line, "#d62728", "--"),
                                    ("after RRT-Connect + smooth_path", polished, "#2ca02c", "-")]:
        ax2.loglog(np.arange(1, len(result.cost_history) + 1), np.maximum(result.cost_history, 1e-3), color=color,
                   lw=2, ls=ls, label=f"CHOMP {name}")
    ax2.set(xlabel="iteration (log scale)", ylabel="obstacle + self-collision cost",
            title="CHOMP's cost: most of the work is in the first steps")
    ax2.legend(fontsize=8)
    ax2.grid(alpha=0.25, which="both")
    fig.tight_layout()
    _save(fig, out_path)


FIGURES: Dict[str, Tuple[str, object]] = {
    "01": ("01_cspace_2link_twin.png", draw_01_cspace_twin),
    "02": ("02_fk_jacobian.png", draw_02_fk_jacobian),
    "03": ("03_ik_branches.png", draw_03_ik_branches),
    "04": ("04_collision_capsules.png", draw_04_collision_capsules),
    "05": ("05_sampling_planners.png", draw_05_sampling_planners),
    "06": ("06_path_smoothing.png", draw_06_path_smoothing),
    "07": ("07_path_vs_trajectory.png", draw_07_path_vs_trajectory),
    "08": ("08_toppra_phase_profile.png", draw_08_toppra_phase),
    "09": ("09_ruckig_vs_toppra.png", draw_09_ruckig_vs_toppra),
    "11": ("11_constrained_motion.png", draw_11_constrained_motion),
    "A1": ("A1_chomp_ur5.png", draw_A1_chomp),
    "A2": ("A2_lp_grid.png", draw_A2_lp_grid),
}


def _file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _images_match(existing: Path, fresh: Path, tol: float = 0.01) -> bool:
    if existing.read_bytes() == fresh.read_bytes():
        return True
    img_a = matplotlib.image.imread(existing)
    img_b = matplotlib.image.imread(fresh)
    if img_a.shape != img_b.shape:
        return False
    return float(np.mean(np.abs(img_a - img_b))) <= tol


def gallery_thumbnail(figure: Path, out_path: Path) -> None:
    """A GALLERY_WIDTH-wide, 256-color copy of a figure (median cut, no dithering: flat plot colors stay flat)."""
    from PIL import Image

    image = Image.open(figure).convert("RGB")   # the figures are opaque: RGBA only by matplotlib's habit
    height = round(image.height * GALLERY_WIDTH / image.width)
    thumb = image.resize((GALLERY_WIDTH, height), Image.LANCZOS)
    thumb.quantize(colors=256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE).save(out_path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate or verify deterministic course figures")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    parser.add_argument("--check", action="store_true", help="Fail if any figure is missing or out of date")
    parser.add_argument("--only", nargs="+", choices=list(FIGURES.keys()), default=list(FIGURES.keys()))
    args = parser.parse_args()

    if args.check:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            stale: List[str] = []
            for key in args.only:
                filename, builder = FIGURES[key]
                expected = args.out_dir / filename
                candidate = tmp_dir / filename
                builder(candidate)
                if not expected.exists() or not _images_match(expected, candidate):
                    stale.append(filename)
                    print(f"STALE/MISSING: {expected}")
                else:
                    print(f"OK: {filename} ({_file_sha256(expected)[:12]})")
                # The gallery's thumbnails belong to the committed figures (docs/figures/), so they're checked only
                # against those: a figure rendered into another --out-dir (a test, another matplotlib) isn't theirs.
                if key in GALLERY and expected.exists() and args.out_dir.resolve() == DEFAULT_OUT_DIR.resolve():
                    thumb, fresh = GALLERY_DIR / filename, tmp_dir / f"thumb-{filename}"
                    gallery_thumbnail(expected, fresh)
                    if not thumb.exists() or not _images_match(thumb, fresh):
                        stale.append(f"gallery/{filename}")
                        print(f"STALE/MISSING: {thumb}")
            return 1 if stale else 0

    from tools.optimize_images import (  # only when writing: --check compares pixels
        optimize_file,
        previous_bytes,
    )

    for key in args.only:
        filename, builder = FIGURES[key]
        out_path = args.out_dir / filename
        previous = previous_bytes(out_path)
        builder(out_path)
        optimize_file(out_path, previous)  # as the optimize-images hook would; an unchanged figure stays byte-equal
        print(f"Wrote {out_path} ({_file_sha256(out_path)[:12]})")
        # The gallery's thumbnails belong to the committed figures, as in --check: a figure written to another
        # --out-dir (a test, another matplotlib) must not overwrite them. One did, and on Python 3.10's matplotlib the
        # committed thumbnail then no longer matched its figure (test_make_figures, CI's 3.10 job only).
        if key in GALLERY and args.out_dir.resolve() == DEFAULT_OUT_DIR.resolve():
            thumb = GALLERY_DIR / filename
            thumb.parent.mkdir(parents=True, exist_ok=True)
            previous = previous_bytes(thumb)
            gallery_thumbnail(out_path, thumb)
            optimize_file(thumb, previous)
            print(f"Wrote {thumb} ({thumb.stat().st_size / 1e3:.1f} kB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
