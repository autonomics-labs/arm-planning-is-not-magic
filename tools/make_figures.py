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
from visualization.palette import (  # noqa: E402
    BLACK,
    BLUE,
    C_ALT,
    C_GOAL,
    C_HIT,
    C_LIMIT,
    C_MAIN,
    C_OBS_ALPHA,
    C_OBS_EDGE,
    C_OBS_FILL,
    C_OK,
    C_PATH,
    C_RAW,
    C_START,
    GREEN,
    JOINTS,
    SERIES,
    T_ALT,
    T_HIT,
    VERMILLION,
)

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

# The chapters show a figure across their content column: 688 CSS px on a desktop browser (measured on the built site
# in Chromium, 1280- and 1440-px windows; 757 px at 1920). Every text in a figure must reach MIN_TEXT_PX there, so a
# figure is drawn about as wide as the column (7 in at 96 px per inch) with 9 pt text, and _save() checks it.
SITE_CONTENT_PX = 688
MIN_TEXT_PX = 12
MIN_TEXT_CONTRAST = 4.5        # every text against the white figure (WCAG 1.4.3), coloured labels included
FIG_W = 7.0                    # inches: one figure across the column

# One palette for every figure, in the widgets' roles: visualization/palette.py (notebooks can import it too).
plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9,
    "axes.titlesize": 9.5,
    "axes.labelsize": 9,
    "xtick.labelsize": 9,
    "ytick.labelsize": 9,
    "legend.fontsize": 9,
    "figure.titlesize": 10,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.prop_cycle": matplotlib.cycler(color=SERIES),
    "legend.handlelength": 1.6,
    "legend.columnspacing": 1.0,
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
WRAP_LABEL = "band continues on the\nopposite edge: " + r"$-\pi$ and $\pi$" + "\nare the same angle"


def _runs(flags: np.ndarray) -> List[Tuple[int, int]]:
    """(first, last) index of each run of True in a 1-D boolean array."""
    padded = np.concatenate([[False], flags, [False]]).astype(int)
    starts, ends = np.flatnonzero(np.diff(padded) == 1), np.flatnonzero(np.diff(padded) == -1) - 1
    return list(zip(starts, ends))


def _cspace_axes(ax: plt.Axes, T1: np.ndarray, T2: np.ndarray, occ: np.ndarray, alpha: float = C_OBS_ALPHA) -> None:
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


def _sparse_3d_ticks(ax, n: int = 4) -> None:
    """At most n ticks on each axis of a 3D plot: where the axes meet in a corner, more labels overlap."""
    from matplotlib.ticker import MaxNLocator

    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_major_locator(MaxNLocator(n, steps=[1, 2, 5, 10]))


def _wrap_handle() -> plt.Line2D:
    """The legend entry for _cspace_axes' arrowheads."""
    return plt.Line2D([], [], color=C_OBS_EDGE, marker=">", mec="white", mew=0.8, ms=8, ls="none", label=WRAP_LABEL)


def _small_text(fig: plt.Figure, png_width: int) -> List[str]:
    """Texts that would show smaller than MIN_TEXT_PX in the site's content column (a narrower PNG shows 1:1)."""
    from matplotlib.text import Text

    px_per_pt = SAVEFIG_KW["dpi"] / 72 * min(1.0, SITE_CONTENT_PX / png_width)
    return sorted({f"{t.get_text()[:40]!r} ({t.get_fontsize() * px_per_pt:.1f} px)" for t in fig.findobj(Text)
                   if t.get_visible() and t.get_text().strip() and t.get_fontsize() * px_per_pt < MIN_TEXT_PX - 1e-6})


def _low_contrast_text(fig: plt.Figure) -> List[str]:
    """Texts whose colour has under MIN_TEXT_CONTRAST:1 against the white figure (WCAG's relative luminance)."""
    from matplotlib.colors import to_rgb
    from matplotlib.text import Text

    def luminance(color) -> float:
        lin = [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in to_rgb(color)]
        return 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2]

    found = set()
    for t in fig.findobj(Text):
        ratio = 1.05 / (luminance(t.get_color()) + 0.05)
        if t.get_visible() and t.get_text().strip() and ratio < MIN_TEXT_CONTRAST - 1e-9:
            found.add(f"{t.get_text()[:40]!r} ({ratio:.1f}:1)")
    return sorted(found)


def _save(fig: plt.Figure, out_path: Path) -> None:
    from PIL import Image

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, **SAVEFIG_KW)
    with Image.open(out_path) as image:
        small = _small_text(fig, image.width)
    faint = _low_contrast_text(fig)
    plt.close(fig)
    if faint:
        raise ValueError(f"{out_path.name}: text under {MIN_TEXT_CONTRAST}:1 on white (use the palette's T_* text "
                         f"shades): {', '.join(faint[:5])}")
    if small:
        raise ValueError(f"{out_path.name}: text under {MIN_TEXT_PX} px at the site's {SITE_CONTENT_PX} px column "
                         f"(make the figure narrower, not the font bigger): {', '.join(small[:5])}")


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

    fig, (ax_w, ax_c) = plt.subplots(1, 2, figsize=(FIG_W, 4.3))

    # Left: Workspace
    theta = np.linspace(0, 2 * np.pi, 200)
    r_outer, r_inner = robot.l1 + robot.l2, abs(robot.l1 - robot.l2)
    ax_w.plot(r_outer * np.cos(theta), r_outer * np.sin(theta), "--", color=C_RAW, lw=1, label="reach boundary")
    ax_w.plot(r_inner * np.cos(theta), r_inner * np.sin(theta), "--", color=C_RAW, lw=1)
    for cx, cy, r in obstacles:
        ax_w.add_patch(plt.Circle((cx, cy), r, fc=C_OBS_FILL, alpha=C_OBS_ALPHA, ec=C_OBS_EDGE, lw=1.5))

    for q, color, label in ((q_free, C_MAIN, "free pose"), (q_hit, C_HIT, "colliding pose (a link hits)")):
        e, w = robot.link_points(q)
        pts = np.vstack([np.zeros(2), e, w])
        ax_w.plot(pts[:, 0], pts[:, 1], "-o", color=color, lw=3, ms=5, label=label)
    ax_w.scatter([0], [0], s=60, c=BLACK, marker="s", zorder=5)
    ax_w.set_aspect("equal")
    ax_w.set_xlim(-2.0, 2.0)
    ax_w.set_ylim(-2.0, 2.0)
    ax_w.set_xlabel("x [m]")
    ax_w.set_ylabel("y [m]")
    ax_w.set_title("Workspace W: disks + 2-link arm")
    ax_w.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
    ax_w.grid(alpha=0.25)

    # Right: C-space
    _cspace_axes(ax_c, T1, T2, occ)
    ax_c.scatter([q_free[0]], [q_free[1]], c=C_MAIN, ec="white", s=80, zorder=5, label="free")
    ax_c.scatter([q_hit[0]], [q_hit[1]], c=C_HIT, ec="white", marker="X", s=95, zorder=5, label=r"in $C_{obs}$")
    ax_c.set_xlabel(r"$\theta_1$ [rad]")
    ax_c.set_ylabel(r"$\theta_2$ [rad]")
    ax_c.set_title(r"C-space $[-\pi, \pi]^2$: link-based $C_{obs}$")
    handles, _ = ax_c.get_legend_handles_labels()
    ax_c.legend(handles=[*handles, _wrap_handle()], loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=2,
                frameon=False)
    ax_c.grid(alpha=0.25)

    fig.suptitle("Same obstacle: a simple disk in W, a curved C-obstacle in C", fontweight="bold")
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

    fig = plt.figure(figsize=(FIG_W, 4.4))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    ax3d.plot(
        pts9[:, 0], pts9[:, 1], pts9[:, 2],
        "-o", color=C_MAIN, lw=2.5, ms=5.5, label="9-point collision skeleton",
    )
    frame_pts = np.array([T[:3, 3] for T in frames8.values()])
    ax3d.scatter(
        frame_pts[:, 0], frame_pts[:, 1], frame_pts[:, 2],
        c=C_ALT, ec=BLACK, s=45, zorder=6, label="8 URDF frames",
    )
    # Draw small XYZ triads (x, y, z in the colour-blind-safe stand-ins for red, green, blue) at base, elbow, wrist_3, ee_link
    triad_scale = 0.08
    for fname in ("base_link", "forearm_link", "wrist_3_link", "ee_link"):
        T = frames8[fname]
        o = T[:3, 3]
        R = T[:3, :3]
        for col_idx, c in enumerate((VERMILLION, GREEN, BLUE)):
            v = R[:, col_idx] * triad_scale
            ax3d.plot([o[0], o[0] + v[0]], [o[1], o[1] + v[1]], [o[2], o[2] + v[2]], color=c, lw=1.6)
    ax3d.scatter([pts9[3, 0]], [pts9[3, 1]], [pts9[3, 2]], c=VERMILLION, ec=BLACK, marker="^", s=70, zorder=7,
                 label="upper_arm_end (9th point)")
    ax3d.text(frame_pts[-1, 0] + 0.05, frame_pts[-1, 1] + 0.02, frame_pts[-1, 2] - 0.09, "ee_link")
    ax3d.set_xlim(-0.3, 0.7)
    ax3d.set_ylim(-0.3, 0.7)
    ax3d.set_zlim(0.0, 0.7)
    ax3d.view_init(elev=24, azim=-52)
    _sparse_3d_ticks(ax3d, 3)
    ax3d.set_title("UR5: 8 URDF frames vs\n9 skeleton points (axes in m)")
    ax3d.legend(loc="upper center", bbox_to_anchor=(0.5, -0.04), frameon=False)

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
    ax_m.plot(q5_vals, manip, color=C_MAIN, lw=2.2, label=r"manipulability $w(q)$ [left]")
    ax_m.axvline(0.0, color=C_RAW, ls=":", lw=1.2, label=r"wrist singularity: $w = 0$ at $q_5 = 0, \pm\pi$")
    ax_m.set_xlabel(r"Wrist-2 joint angle $q_5$ [rad]")
    ax_m.set_ylabel(r"Yoshikawa $w(q) = \prod \sigma_i$", color=C_MAIN)
    ax_m.tick_params(axis="y", labelcolor=C_MAIN)
    ax_m.set_xlim(-np.pi, np.pi)
    ax_m.set_ylim(-0.005, 0.132)
    ax_m.set_xticks([-np.pi, -np.pi / 2, 0.0, np.pi / 2, np.pi])
    ax_m.set_xticklabels([r"$-\pi$", r"$-\pi/2$", "0", r"$\pi/2$", r"$\pi$"])
    ax_m.grid(alpha=0.25)

    ax_v = ax_m.twinx()
    ax_v.plot(q5_vals, np.minimum(qdot_exact, 4.2), "--", color=C_HIT, lw=1.7, label=r"exact $J^{-1}\mathcal{V}$ (blows up) [right]")
    ax_v.plot(q5_vals, qdot_dls, "-", color=C_OK, lw=2.0, label=rf"DLS ($\lambda={lam}$) [right]")
    ax_v.set_ylabel(r"Joint speed $\|\dot{q}\|_2$ [rad/s]", color=T_HIT)
    ax_v.tick_params(axis="y", labelcolor=T_HIT)
    ax_v.set_ylim(0.0, 4.6)
    ax_v.set_title(r"At $q_5=0$: $w(q)\to 0$," + "\nand DLS keeps the speed bounded")

    lines1, labels1 = ax_m.get_legend_handles_labels()
    lines2, labels2 = ax_v.get_legend_handles_labels()
    ax_m.legend(lines1 + lines2, labels1 + labels2, loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)

    fig.tight_layout(w_pad=1.5)
    _save(fig, out_path)


def draw_03_ik_branches(out_path: Path) -> None:
    """Ch 03: Up to 8 exact closed-form UR5 IK branches for one target pose."""
    robot = UR5RobotModel()
    q_seed = np.array([0.35, -1.1, 1.15, -1.25, -1.55, 0.2])
    T_target = robot.fk(q_seed)
    solutions = URKinematics(robot.kinematics).inverse_kinematics(T_target)
    max_err = max(float(np.linalg.norm(robot.fk(q)[:3, 3] - T_target[:3, 3])) for q in solutions)

    fig = plt.figure(figsize=(FIG_W, 4.6))
    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    colors = SERIES[:len(solutions)]

    for idx, (q, col) in enumerate(zip(solutions, colors)):
        pts = robot.link_positions(q)
        ax3d.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color=col, lw=2, ms=3.5, alpha=0.85, label=f"Branch {idx + 1}")

    ee = T_target[:3, 3]
    ax3d.scatter([ee[0]], [ee[1]], [ee[2]], c=C_GOAL, ec=BLACK, marker="*", s=220, zorder=10, label="target pose")
    _sparse_3d_ticks(ax3d, 3)
    ax3d.set_title(f"{len(solutions)} exact UR5 IK branches (axes in m)\nmax FK error {max_err:.1e} m")
    ax3d.legend(loc="upper center", bbox_to_anchor=(0.5, -0.04), ncol=3, frameon=False, columnspacing=0.8)

    ax_bar = fig.add_subplot(1, 2, 2)
    im = ax_bar.imshow(solutions, aspect="auto", cmap="RdBu_r", vmin=-np.pi, vmax=np.pi)
    ax_bar.set_xticks(range(6))
    ax_bar.set_xticklabels([f"q{i + 1}" for i in range(6)])
    ax_bar.set_yticks(range(len(solutions)))
    ax_bar.set_yticklabels([f"Branch {i + 1}" for i in range(len(solutions))])
    for tick, color in zip(ax_bar.get_yticklabels(), colors):     # each row named in its branch's colour, as on the left
        tick.set_bbox({"boxstyle": "round,pad=0.15", "fc": "none", "ec": color, "lw": 2})
    ax_bar.set_title("Joint angles per IK branch")
    fig.colorbar(im, ax=ax_bar, fraction=0.046, pad=0.04, label="angle [rad]")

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

    fig = plt.figure(figsize=(FIG_W, 4.4))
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
        draw_capsule(p1[i], p2[i], radii[i], C_HIT if clearances[i] <= 0.0 else C_MAIN)
    # Joint housings (#86): short capsules fixed to a link where the real arm bulges out past the
    # chain (the elbow, the wrists). With the chain they enclose UR's collision mesh.
    starts, ends = robot.capsule_segments(q)
    for a, b, r in zip(starts[len(radii):], ends[len(radii):], robot.housings[1]):
        hit = min(Box.segment_distances([box], a[None], b[None])[0, 0],
                  Sphere.segment_distances([sphere], a[None], b[None])[0, 0]) <= r
        draw_capsule(a, b, r, C_HIT if hit else C_ALT, fracs=(0.5,))

    # Box wireframe
    hx, hy, hz = box.size / 2.0
    cx, cy, cz = box.center
    for sx in (-hx, hx):
        for sy in (-hy, hy):
            ax3d.plot([cx + sx, cx + sx], [cy + sy, cy + sy], [cz - hz, cz + hz], color=C_OBS_EDGE, lw=1.4)
    for sz in (-hz, hz):
        xs = [cx - hx, cx + hx, cx + hx, cx - hx, cx - hx]
        ys = [cy - hy, cy - hy, cy + hy, cy + hy, cy - hy]
        ax3d.plot(xs, ys, [cz + sz] * 5, color=C_OBS_EDGE, lw=1.4)

    # Sphere wireframe
    phi, th = np.mgrid[0:np.pi:10j, 0:2 * np.pi:16j]
    ax3d.plot_wireframe(
        sphere.center[0] + sphere.radius * np.sin(phi) * np.cos(th),
        sphere.center[1] + sphere.radius * np.sin(phi) * np.sin(th),
        sphere.center[2] + sphere.radius * np.cos(phi),
        color=C_OBS_EDGE, alpha=0.45, lw=0.7,
    )
    ax3d.set_xlim(-0.2, 0.7)
    ax3d.set_ylim(-0.2, 0.7)
    ax3d.set_zlim(0.0, 0.8)
    ax3d.set_title(f"UR5 capsules, a box and a sphere\n(in_collision={cm.in_collision(q)}; axes in m)")
    _sparse_3d_ticks(ax3d, 3)
    from matplotlib.lines import Line2D
    ax3d.legend(handles=[Line2D([], [], color=C_MAIN, lw=3, label="chain capsule"),
                         Line2D([], [], color=C_ALT, lw=3, label="joint housing"),
                         Line2D([], [], color=C_HIT, lw=3, label="in collision"),
                         Line2D([], [], color=C_OBS_EDGE, lw=1.4, label="obstacle")],
                loc="upper center", bbox_to_anchor=(0.5, -0.04), ncol=2, frameon=False)

    ax_c = fig.add_subplot(1, 2, 2)
    labels = ["Base", "Shoulder", "UpperArm", "Elbow", "Forearm", "Wrist1", "Wrist2", "Wrist3"]
    bar_cols = [C_HIT if c <= 0.0 else C_MAIN for c in clearances]
    ax_c.barh(range(len(labels)), clearances, color=bar_cols, alpha=0.85)
    ax_c.axvline(0.0, color=C_LIMIT, lw=1.5, ls="--", label="collision: distance = radius")
    ax_c.set_yticks(range(len(labels)))
    ax_c.set_yticklabels(labels)
    ax_c.set_xlabel("Clearance: distance - radius [m]")
    ax_c.set_title("Each capsule's clearance\nto the box and the sphere")
    ax_c.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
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

    fig, axes = plt.subplots(2, 2, figsize=(FIG_W, 7.6), sharex=True, sharey=True)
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
                ax.scatter([a[0]], [a[1]], c=C_MAIN, s=10, alpha=0.9)
            else:
                col = C_ALT if tree_tag == "goal" else C_MAIN
                ax.plot([a[0], b[0]], [a[1], b[1]], color=col, lw=0.8, alpha=0.6)
        for a, b in rewires:
            ax.plot([a[0], b[0]], [a[1], b[1]], color=C_OK, lw=1.0, alpha=0.8)

        pts = np.vstack(path)
        ax.plot(pts[:, 0], pts[:, 1], "-o", color=C_PATH, lw=2.4, ms=3.5, zorder=5, label="Final path")
        ax.scatter([q_start[0]], [q_start[1]], c=C_START, ec=BLACK, s=90, zorder=6)
        ax.scatter([q_goal[0]], [q_goal[1]], c=C_GOAL, ec=BLACK, marker="*", s=170, zorder=6)

        plen = sum(np.linalg.norm(path[i + 1] - path[i]) for i in range(len(path) - 1))
        ax.set_title(f"{title}: {plen:.2f} rad\n{stats['nodes']} nodes, {stats['collision_checks']} checks")
        ax.grid(alpha=0.2)

    for ax in axes[1]:
        ax.set_xlabel(r"$\theta_1$ [rad]")
    for ax in axes[:, 0]:
        ax.set_ylabel(r"$\theta_2$ [rad]")
    key = [
        plt.Line2D([], [], color=C_START, marker="o", mec=BLACK, ms=9, ls="none", label="start"),
        plt.Line2D([], [], color=C_GOAL, marker="*", mec=BLACK, ms=13, ls="none", label="goal"),
        plt.Line2D([], [], color=C_PATH, marker="o", lw=2.4, ms=3.5, label="path found"),
        plt.Rectangle((0, 0), 1, 1, fc=C_OBS_FILL, alpha=C_OBS_ALPHA, ec=C_OBS_EDGE, label=r"$C_{obs}$"),
        plt.Line2D([], [], color=C_MAIN, lw=1.2, label="tree edge (from the start)"),
        plt.Line2D([], [], color=C_ALT, lw=1.2, label="RRT-Connect: tree from the goal"),
        plt.Line2D([], [], color=C_OK, lw=1.2, label="RRT*: rewired edge"),
        plt.Line2D([], [], color=C_MAIN, marker="o", ms=4, ls="none", label="PRM: sampled milestone"),
        _wrap_handle(),
    ]
    fig.legend(handles=key, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle("From-scratch planners (planners/scratch.py)\nsolving the 2-DOF C-space", fontweight="bold")
    fig.tight_layout(rect=(0, 0.14, 1, 1))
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

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(FIG_W, 4.6))
    _cspace_axes(ax1, T1, T2, occ)
    raw_arr, short_arr, smooth_arr = np.vstack(raw), np.vstack(short), np.vstack(smooth)
    ax1.plot(raw_arr[:, 0], raw_arr[:, 1], "--o", color=C_RAW, lw=1.4, ms=3, label=f"raw RRT ({len(raw)} wpts, {plen(raw):.2f} rad)")
    ax1.plot(short_arr[:, 0], short_arr[:, 1], "-s", color=C_ALT, lw=2.0, ms=5, label=f"shortcut ({len(short)} wpts, {plen(short):.2f} rad)")
    ax1.plot(smooth_arr[:, 0], smooth_arr[:, 1], "-", color=C_MAIN, lw=2.5, label=f"smooth_path ({len(smooth)} pts, {plen(smooth):.2f} rad)")
    ax1.set_xlabel(r"$\theta_1$ [rad]")
    ax1.set_ylabel(r"$\theta_2$ [rad]")
    ax1.set_title("In C-space: zig-zag, shortcut, spline")
    handles, _ = ax1.get_legend_handles_labels()
    fig.legend(handles=[*handles, _wrap_handle()], loc="lower center", ncol=2, frameon=False,
               bbox_to_anchor=(0.5, 0.0))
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
    ax2.plot(s_smooth[1:-1], curvature, "-", color=C_MAIN, lw=2.2)
    s_short, turn_short = arc_length(short_arr), turns_deg(short_arr)
    top = 1.35 * curvature.max()
    ax2.text(s_smooth[-1], 0.3 * top, f"smooth_path:\nfinite\ncurvature,\n{turn_smooth.sum():.0f}° in total",
             ha="right", va="bottom", color=C_MAIN)
    for i, (s_corner, angle) in enumerate(zip(s_short[1:-1], turn_short)):
        ax2.axvline(s_corner, color=C_ALT, lw=2.0)
        height = 0.97 if i == len(turn_short) - 1 else 0.62      # stacked: the labels are wider than the gaps
        ax2.annotate(f"kink: {angle:.0f}°", xy=(s_corner, top * height), xytext=(4, -2),
                     textcoords="offset points", ha="left", va="top", color=T_ALT)
    ax2.set_ylim(0, top)
    ax2.set_xlabel("Arc length along the path [rad]")
    ax2.set_ylabel("Curvature [deg per rad travelled]")
    ax2.set_title("Shortcut corners turn in zero length;\nthe spline spreads its turning out")
    ax2.grid(alpha=0.25)

    fig.tight_layout(rect=(0, 0.17, 1, 1))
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

    fig, (ax_p, ax_t) = plt.subplots(1, 2, figsize=(FIG_W, 3.6))
    for j, label in ((0, "base q0"), (1, "shoulder q1"), (2, "elbow q2")):
        ax_p.plot(s_norm, path_arr[:, j], lw=2.2, color=JOINTS[j], ls=("-", "--", "-.")[j], label=label)
    ax_p.set_xlabel("Path progress s (no unit)")
    ax_p.set_ylabel("Joint angle [rad]")
    ax_p.set_title("1. The path q(s): no clock")
    ax_p.legend(loc="center", bbox_to_anchor=(0.6, 0.4))     # in the gap between the curves
    ax_p.grid(alpha=0.25)

    ax_t.plot(t_fast, q_fast[:, 0], lw=2.3, color=C_MAIN, label=f"fast timing ({t_fast[-1]:.2f} s)")
    ax_t.plot(t_slow, q_slow[:, 0], lw=2.3, ls="--", color=C_ALT, label=f"conservative ({t_slow[-1]:.2f} s)")
    ax_t.set_xlabel("Time t [s]")
    ax_t.set_ylabel("Base joint q0 [rad]")
    ax_t.set_title("2. Two timings: q(t) = q(s(t))")
    ax_t.legend()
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

    fig, (ax_ph, ax_vel) = plt.subplots(1, 2, figsize=(FIG_W, 4.2))
    ax_ph.plot(s_sm, sd_sm, lw=2.4, color=C_MAIN, label=f'"smooth" ({t_sm[-1]:.2f} s)')
    ax_ph.plot(s_st, sd_st, lw=2.0, ls="--", color=C_ALT, label=f'"stop_at_waypoints" ({t_st[-1]:.2f} s)')
    ax_ph.set_xlabel("Arc length s [rad]")
    ax_ph.set_ylabel(r"Path speed $\dot{s}$ [rad/s]")
    ax_ph.set_title("Phase plane: through the corner,\nor a full stop at it")
    ax_ph.legend(title="mode", loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
    ax_ph.grid(alpha=0.25)

    vel_sm = np.diff(q_sm, axis=0) / np.diff(t_sm)[:, None]
    t_mid = 0.5 * (t_sm[:-1] + t_sm[1:])
    for j, ls in zip(range(3), ("-", "--", "-.")):
        ax_vel.plot(t_mid, vel_sm[:, j], lw=1.8, ls=ls, color=JOINTS[j], label=f"joint {j}")
    ax_vel.axhline(v_max[0], color=C_LIMIT, ls=":", lw=1.2, label="v_max")
    ax_vel.axhline(-v_max[0], color=C_LIMIT, ls=":", lw=1.2)
    ax_vel.set_ylim(-1.15 * v_max[0], 1.15 * v_max[0])
    ax_vel.set_xlabel("Time [s]")
    ax_vel.set_ylabel("Joint velocity [rad/s]")
    ax_vel.set_title("Joint velocities stay under v_max:\nacceleration is the active limit")
    ax_vel.legend(ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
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
    fig, (ax_ph, ax_acc) = plt.subplots(1, 2, figsize=(FIG_W, 4.0))
    for intervals, color, lw, dots in ((64, C_RAW, 1.4, False), (8, C_MAIN, 2.2, True)):
        grid, _, sd = topp_on_grid([3.0, 3.0], [a_max, a_max], intervals)
        s, acc, start = motion_between_gridpoints(grid, sd)
        label = f"{intervals} intervals, {3 * intervals} LPs"
        ax_ph.plot(grid, sd, lw=lw, color=color, marker="o" if dots else None, ms=5, label=label)
        ax_acc.plot(s, acc[:, 1], lw=lw, color=color, label=f"{intervals} intervals: peak {np.abs(acc).max():.2f} rad/s$^2$")
        if dots:
            ax_acc.plot(s[start], acc[start, 1], "o", ms=5, color=color)
    ax_ph.set_xlabel("Path parameter s")
    ax_ph.set_ylabel(r"Path speed $\dot{s}$ [1/s]")
    ax_ph.set_title("Time-optimal path speed: one dot\nper gridpoint (3 LPs each)")
    ax_ph.legend()
    ax_ph.grid(alpha=0.25)
    for sign in (1, -1):
        ax_acc.axhline(sign * a_max, color=C_LIMIT, ls="--", lw=1.2, label="a_max" if sign > 0 else None)
    ax_acc.set_xlabel("Path parameter s")
    ax_acc.set_ylabel(r"Joint 2 acceleration [rad/s$^2$]")
    ax_acc.set_title("Within a_max at the dots;\nbetween them, no LP looked")
    ax_acc.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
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

    fig, axes = plt.subplots(4, 1, figsize=(FIG_W, 7.0), sharex=True)
    titles = ["Position [rad]", "Velocity [rad/s]", r"Acceleration [rad/s$^2$]", r"Jerk [rad/s$^3$]"]
    limits = [None, v_max[0], a_max[0], j_max[0]]

    for row, (ax, ylab, lim) in enumerate(zip(axes, titles, limits)):
        tx_t, val_t = dt_t[2 * row], dt_t[2 * row + 1][:, 0]
        tx_r, val_r = dt_r[2 * row], dt_r[2 * row + 1][:, 0]
        ax.plot(tx_t, val_t, "--", color=C_ALT, lw=1.8, label=f"TOPP-RA ({t_top[-1]:.2f} s)")
        ax.plot(tx_r, val_r, "-", color=C_MAIN, lw=2.0, label=f"Ruckig ({t_ruk[-1]:.2f} s)")
        if lim is not None:
            ax.axhline(lim, color=C_LIMIT, ls=":", lw=1.0)
            ax.axhline(-lim, color=C_LIMIT, ls=":", lw=1.0)
        if row == 3:
            ax.set_ylim(-j_max[0] * 1.6, j_max[0] * 1.6)
            ax.text(1.2, j_max[0] * 1.55, "TOPP-RA's jerk spikes run far off this scale", color=T_ALT, va="top")
        ax.set_ylabel(ylab)
        ax.grid(alpha=0.25)

    axes[0].legend(loc="upper left")
    axes[0].set_title("Base joint: TOPP-RA (minimal time) vs Ruckig (bounded jerk)")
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

    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(FIG_W, 4.4))
    ax_l.semilogy(*lines["A"], lw=2.0, color=C_MAIN, label="line A: 40 cm sideways")
    ax_l.semilogy(*lines["D"], lw=2.0, color=C_ALT, label="line D: 50 cm straight out")
    ax_l.axhline(0.05, color=C_LIMIT, ls=":", lw=1.2, label="max_joint_step = 0.05 rad")
    stopped_at = stop.fraction * 0.50
    ax_l.axvline(stopped_at, color=C_HIT, ls="--", lw=1.2)
    ax_l.annotate(f"cartesian_line stops\nhere ({stop.fraction:.0%}): the elbow\nstraightens, a singularity,\n"
                  "and the joints race", xy=(stopped_at, 0.05), xytext=(0.02, 0.25), color=T_HIT,
                  arrowprops={"arrowstyle": "->", "color": C_HIT})
    ax_l.set_xlabel("Distance moved along the line [m]")
    ax_l.set_ylabel("Largest joint step per 5 mm [rad]")
    ax_l.set_title("1. A straight line by IK every 5 mm,\nnear the edge of reach")
    ax_l.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
    ax_l.grid(alpha=0.25, which="both")

    progress = np.linspace(0.0, 1.0, len(tilt))
    ax_r.fill_between(progress, 0, 5, color=C_OK, alpha=0.3, label="allowed: within 5° of upright")
    ax_r.plot(progress, tilt, lw=2.0, color=C_MAIN, label=f"plain RRT-Connect (worst {tilt.max():.0f}°)")
    ax_r.set_xlabel("Progress along the path")
    ax_r.set_ylabel("Cup tilt [deg]")
    ax_r.set_ylim(0, 180)
    ax_r.set_title("2. An unconstrained plan\ntips the cup")
    ax_r.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), frameon=False)
    ax_r.grid(alpha=0.25)

    fig.tight_layout()
    _save(fig, out_path)


def draw_13_informed_rrt_star(out_path: Path) -> None:
    """Ch 13: the ellipse that can hold a shorter path (2-DOF scene), and cost against collision checks on demo 00's
    scene (UR5, one turn per joint): rrt_star as shipped, the same loop kept going, and Informed RRT*."""
    from matplotlib.patches import Ellipse

    from planners import ellipsoid_volume_ratio, informed_rrt_star, informed_sample

    demo13 = importlib.import_module("demos.13_informed_rrt_star")
    robot = Planar2LinkRobot(CH05_DISKS)
    space = JointStateSpace(robot)
    T1, T2, occ = _cspace_obstacle_grid(robot, n=180)
    q_start, q_goal = np.array([-0.5, -1.0]), np.array([1.6, -1.0])  # a band of C_obs part-way in the line
    assert not robot.in_collision(q_start) and not robot.in_collision(q_goal)
    path, stats = informed_rrt_star(space, q_start, q_goal, step_size=0.5, edge_step=0.05, rewire_radius=1.1,
                                    seed=42, max_iters=2000, timeout=1e9)
    assert path is not None
    costs = [h[3] for h in stats["history"]]
    c_first, c_last = costs[0], costs[-1]
    c_min = float(np.linalg.norm(q_goal - q_start))
    centre, angle = (q_start + q_goal) / 2, 0.0   # the start-goal line is the theta_1 axis here

    ur5, iters, curves = demo13.make_space(full=False), 1000, {name: [] for name in demo13.VARIANTS}
    for seed in range(1, 4):
        for name in demo13.VARIANTS:
            curves[name].append(demo13.run(ur5, name, seed, iters)[1])
    seed1 = curves[demo13.VARIANTS[2]][0]
    lo, hi = ur5.lower, ur5.upper
    ratios = [1 / ellipsoid_volume_ratio(demo13.demo00.Q_START, demo13.demo00.Q_GOAL, c, lo, hi)
              for c in (seed1[0][1], seed1[-1][1])]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(FIG_W, 4.6), gridspec_kw={"width_ratios": [1, 1.05]})
    _cspace_axes(ax1, T1, T2, occ)
    rng = np.random.default_rng(0)
    uniform = rng.uniform(-np.pi, np.pi, size=(300, 2))
    informed = np.array([informed_sample(q_start, q_goal, c_first, rng) for _ in range(300)])
    ax1.scatter(*uniform.T, s=7, color=C_RAW, alpha=0.7, lw=0, label="uniform samples")
    ax1.scatter(*informed.T, s=9, color=C_MAIN, lw=0, label=f"informed samples ({c_first:.2f} rad path)")
    for c, ls in [(c_first, "--"), (c_last, "-")]:
        ax1.add_patch(Ellipse(centre, c, np.sqrt(c**2 - c_min**2), angle=angle, fill=False, color=C_PATH, lw=1.4,
                              ls=ls))
    pts = np.vstack(path)
    ax1.plot(pts[:, 0], pts[:, 1], "-o", color=C_PATH, lw=2.2, ms=3, zorder=5, label=f"best path ({c_last:.2f} rad)")
    ax1.scatter([q_start[0]], [q_start[1]], c=C_START, ec=BLACK, s=90, zorder=6)
    ax1.scatter([q_goal[0]], [q_goal[1]], c=C_GOAL, ec=BLACK, marker="*", s=170, zorder=6)
    ax1.set(xlim=(-np.pi, np.pi), ylim=(-np.pi, np.pi), xlabel=r"$\theta_1$ [rad]" + f"\nUR5, 6 joints: 1 in {ratios[0]:,.0f} of the box at the first path,\n1 in {ratios[1]:,.0f} at {seed1[-1][1]:.2f} rad",
            ylabel=r"$\theta_2$ [rad]",
            title=f"2-joint arm: a path shorter than {c_first:.2f} rad lies inside\nthe dashed ellipse, one shorter than {c_last:.2f} inside the solid")
    ax1.grid(alpha=0.2)

    demo13.draw_curves(ax2, curves, 6_000, colors=[C_ALT, C_HIT, C_MAIN])  # every run is longer than 6,000 checks
    ax2.set_title("UR5, demo 00's scene: cost of the best\npath so far (median and range, 3 seeds)")
    ax2.grid(alpha=0.25)
    handles = [*ax1.get_legend_handles_labels()[0], *ax2.get_legend_handles_labels()[0]]
    fig.legend(handles=[plt.Line2D([], [], color=C_PATH, lw=1.4, ls="--", label="ellipse, first path"),
                        plt.Line2D([], [], color=C_PATH, lw=1.4, label="ellipse, best path"), *handles,
                        _wrap_handle()], loc="lower center", ncol=2, frameon=False, bbox_to_anchor=(0.5, 0.0))
    fig.tight_layout(rect=(0, 0.27, 1, 1))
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

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(FIG_W, 4.4))
    runs = [("straight line", np.array([start, goal]), C_RAW, "-"),
            ("RRT-Connect + smooth_path", np.array(smoothed), C_MAIN, "-"),
            ("CHOMP from the straight line", from_line.path, C_HIT, "--"),
            ("RRT-Connect + smooth_path, then CHOMP", polished.path, C_OK, "-")]
    for name, path, color, ls in runs:
        c = clearance_cm(path)
        ax1.plot(np.linspace(0, 1, len(c)), c, color=color, lw=2, ls=ls, label=f"{name} ({length(path):.2f} rad)")
    ax1.axhline(0, color=C_LIMIT, lw=1)
    ax1.axhline(5, color=C_LIMIT, lw=1, ls=":", label="CHOMP's 5 cm margin")
    ax1.set(xlabel="progress along the path", ylabel="closest capsule to an obstacle [cm]",
            title="Clearance along each path\n(demo 00's scene)")
    fig.legend(*ax1.get_legend_handles_labels(), loc="lower center", bbox_to_anchor=(0.5, 0.0), ncol=2, frameon=False)
    ax1.grid(alpha=0.25)
    for name, result, color, ls in [("from the straight line", from_line, C_HIT, "--"),
                                    ("after RRT-Connect + smooth_path", polished, C_OK, "-")]:
        ax2.loglog(np.arange(1, len(result.cost_history) + 1), np.maximum(result.cost_history, 1e-3), color=color,
                   lw=2, ls=ls, label=f"CHOMP {name}")
    ax2.set(xlabel="iteration (log scale)", ylabel="obstacle + self-collision cost",
            title="CHOMP's cost: most of the work\nis in the first steps")    # its two runs: the key below
    ax2.grid(alpha=0.25, which="both")
    fig.tight_layout(rect=(0, 0.16, 1, 1))
    _save(fig, out_path)


# Chapter 15's timings. Wall-clock time cannot be redrawn to the pixel, so the left panel plots the numbers section 1
# of ``python demos/15_production_speed.py`` printed (5000 random configurations, best of 3, on the machine named in
# CH15_MACHINE): re-run that command and paste its section 1 here when the chapter's text changes. The right panel
# is recomputed: the planners are seeded.
CH15_MACHINE = "Apple M3 Pro, Dec 2026"
CH15_SCALAR_US = 32.7
CH15_BATCH_US = {1: 53.45, 10: 16.95, 100: 6.01, 1000: 4.31}


def draw_15_production_speed(out_path: Path) -> None:
    """Chapter 15: the cost of one check against the size of the batch, and what a thinner robot model does to the
    paths it plans (demo 00's scene, UR5)."""
    demo15 = importlib.import_module("demos.15_production_speed")
    robot = UR5RobotModel()
    manager = demo15.demo00.SCENE.apply_collision(robot)
    rows = demo15.path_validity(robot, manager, range(1, 101))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(FIG_W, 4.2))
    sizes = list(CH15_BATCH_US)
    ax1.loglog(sizes, list(CH15_BATCH_US.values()), "o-", color=C_MAIN, lw=2, label="batch of B")
    ax1.axhline(CH15_SCALAR_US, color=C_HIT, lw=2, ls="--", label="scalar, one at a time")
    ax1.set(xlabel="batch size B (log scale)", ylabel="microseconds per configuration (log scale)",
            title="A batch beats one-by-one\nonly from a few configurations up")
    ax1.set_yticks([4, 6, 10, 20, 40, 60])
    ax1.yaxis.set_major_formatter(matplotlib.ticker.ScalarFormatter())
    ax1.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
    ax1.set_xticks(sizes)
    ax1.xaxis.set_major_formatter(matplotlib.ticker.ScalarFormatter())
    ax1.legend(frameon=False, loc="lower left")
    ax1.grid(alpha=0.25, which="both")

    names = ["1\nsphere", "2\nspheres", "4\nspheres", "capsules"]
    valid = [r[2] for r in rows]
    bars = ax2.bar(names, valid, color=[C_HIT, C_HIT, C_HIT, C_OK])
    ax2.bar_label(bars, labels=[f"{v}" for v in valid], padding=2)
    ax2.set(ylim=(0, 110), ylabel="paths valid under the capsule checker\n(of 100 RRT-Connect plans)",
            title="A thinner model plans paths\nthat the capsule model rejects")
    ax2.grid(alpha=0.25, axis="y")
    fig.tight_layout(rect=(0, 0.19, 1, 1))
    fig.text(0.02, 0.115, "All 100 plans found a path. Capsules: a few paths pass the planner's 0.1 rad checks but touch an\n"
             "obstacle between samples at the 0.02 rad re-check (chapter 04's step size lesson).", ha="left")
    fig.text(0.02, 0.01, f"Left panel measured on {CH15_MACHINE}; your numbers will differ, the shape won't.\n"
             "Right-panel counts can shift by a path or two between machines.", ha="left")
    _save(fig, out_path)


def draw_14_optimization(out_path: Path) -> None:
    """Chapter 14: which side of the obstacle an optimiser ends on. Left: a disk on the straight line, in
    2-D, three optimisers started from paths that bulge above or below it. Right: the UR5 and a wall: how far along the wall the arm
    reaches as it passes the wall's plane, on the seed against on TrajOpt-lite's result. Deterministic: TrajOpt-lite
    and CHOMP have no randomness, and STOMP's noise and the sampling planner are seeded."""
    demo14 = importlib.import_module("demos.14_optimization_planning")
    robot = UR5RobotModel()
    checker = demo14.WINDOWS.apply_collision(robot)
    start, goal = importlib.import_module("demos.00_start_here").Q_START, importlib.import_module("demos.00_start_here").Q_GOAL
    colors = dict(zip(demo14.TOY_METHODS, SERIES))

    fig, (ax1, ax3) = plt.subplots(1, 2, figsize=(FIG_W - 1.0, 3.6))
    ax1.add_patch(plt.Circle(demo14.TOY_CENTRE, demo14.TOY_RADIUS, fc=C_OBS_FILL, alpha=C_OBS_ALPHA, ec=C_OBS_EDGE, lw=1.5))
    for bulge, ls in ((0.15, "-"), (-0.15, "--")):
        seed = demo14.toy_seed(bulge)
        ax1.plot(*seed.T, color=C_RAW, lw=1, ls=ls, label="seed" if bulge > 0 else None)
        for name, method in demo14.TOY_METHODS.items():
            ax1.plot(*method(seed).T, color=colors[name], lw=1.8, ls=ls, label=name if bulge > 0 else None)
    ax1.plot([], [], color="black", ls="-", label="solid: bulge up")
    ax1.plot([], [], color="black", ls="--", label="dashed: bulge down")
    ax1.set(aspect="equal", xlim=(-0.05, 1.05), ylim=(-0.4, 0.4), xlabel="x [m]", ylabel="y [m]",
            title="a disk on the straight line:\nthe seed's side is kept")
    ax1.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2, frameon=False, columnspacing=0.8)

    bodies = demo14.BodyPoints(checker)
    seed_y, result_y = [], []
    for seed in (1, 2, 4):          # 1 and 2 go round the near end, 4 through the low window
        sampled = demo14.seed_path(robot, start, goal, seed)
        result = demo14.trajopt(checker, start, goal, initial=sampled)
        seed_y.append(demo14.wall_crossing(bodies, sampled))
        result_y.append(demo14.wall_crossing(bodies, result.path))
    ax3.axhline(demo14.WALL_Y0, color=C_OBS_EDGE, lw=0.8)
    ax3.axvline(demo14.WALL_Y0, color=C_OBS_EDGE, lw=0.8)
    ax3.plot([0, 0.6], [0, 0.6], color=C_RAW, lw=0.8, ls=":")
    ax3.scatter(seed_y, result_y, s=28, color=SERIES[1], zorder=3, label="3 RRT-Connect seeds")
    ax3.text(0.59, 0.02, "round the wall's\nnear end", ha="right", va="bottom", color=C_OBS_EDGE)
    ax3.text(0.59, 0.59, "through the\nlow window", ha="right", va="top", color=C_OBS_EDGE)
    ax3.set(xlim=(0, 0.6), ylim=(0, 0.6), xlabel="seed: reach along the wall [m]", ylabel="after TrajOpt-lite [m]",
            title="UR5 and a wall: the seed's\nroute is kept (lines: the wall's start)")
    ax3.legend(loc="center left", bbox_to_anchor=(0.0, 0.62), frameon=False, handletextpad=0.2)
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
    "13": ("13_informed_rrt_star.png", draw_13_informed_rrt_star),
    "14": ("14_optimization_planning.png", draw_14_optimization),
    "15": ("15_production_speed.png", draw_15_production_speed),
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
    """A GALLERY_WIDTH-wide, 256-color copy of a figure, no dithering: flat plot colors stay flat. Octree, not median
    cut: median cut merged the small yellow goal star into olive, and its files came out about twice the size."""
    from PIL import Image

    image = Image.open(figure).convert("RGB")   # the figures are opaque: RGBA only by matplotlib's habit
    height = round(image.height * GALLERY_WIDTH / image.width)
    thumb = image.resize((GALLERY_WIDTH, height), Image.LANCZOS)
    thumb.quantize(colors=256, method=Image.Quantize.FASTOCTREE, dither=Image.Dither.NONE).save(out_path)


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
