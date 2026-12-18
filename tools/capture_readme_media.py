#!/usr/bin/env python3
"""Regenerate the README's screenshots and hero GIF from the real code.

Every image the README shows is a capture of this repo running: the demos' own 3D viewer
(visualization/viser_visualizer.py) draws the URDF, the scenes and their planned motion, rendered in a headless
Chromium. Terminal images are the real output of the commands they name.

Setup (once):

    pip install -e ".[all]" playwright pyoxipng
    # Install ffmpeg and gifsicle too (e.g. brew install ffmpeg gifsicle).
    python -m playwright install chromium

Run from the repo root:

    python tools/capture_readme_media.py              # everything -> docs/assets/
    python tools/capture_readme_media.py --only hero  # one item: hero, planners, terminal, controller
    python tools/capture_readme_media.py --hero-seeds 30   # no capture: the hero's race on seeds 1-30, summarized
    python tools/capture_readme_media.py --social-preview  # only on purpose: rebuild the frozen social preview

What it writes to docs/assets/:

    hero.gif                    demo 00's problem (demos/00_start_here.py) solved by RRT-Connect, PRM, RRT and RRT*,
                                each shortened with chapter 06's point shortcuts and timed with TOPP-RA; the shortest
                                motion plays last, at real speed, with planning and motion times both shown (viser)
    hero.mp4                    the same animation as a video, which the docs site plays (needs ffmpeg)
    hero_still.png              one frame of it, labels included: the README's reduced-motion fallback
    start_here_viser.png        an unlabelled mid-motion frame from the hero
    planners_viser.png          demos/05_planners_3d.py: several planners' paths overlaid (viser)
    compare_planners.png        terminal output of `python demos/05_compare_planners.py`
    exercises_check.png         terminal output of `python -m exercises check 05`, first with a classic bug
                                planted in a temporary copy (your own exercise file is never touched), then
                                with the reference solution
    tracking_controller.png     the error plot of `python demos/10_tracking_controller.py`

docs/assets/social-preview.png, the repo's link preview, is frozen: nothing above rewrites it. GitHub keeps its own
copy, uploaded by hand in the repo's Settings -> Social preview (there is no API), so a regenerated file would only
drift from what GitHub shows. tests/test_social_preview.py pins its sha256. To change it on purpose, run
--social-preview (its left half kept, the right half the hero's winner at the goal with its tool path), update the
test's hash, and re-upload the file in Settings.

The chapter 01 and chapter 05 images in the README reuse docs/figures/*.png, which tools/make_figures.py
renders from the same code the notebooks run.

Planning and smoothing are seeded (OMPL 2.0.1 for the comparison still). The hero's scratch planners stop after
a fixed iteration budget. macOS uses Metal; elsewhere Chromium uses SwiftShader. Lighting may vary by renderer.
"""

import argparse
import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "docs" / "assets"
sys.path.insert(0, str(REPO))

GIF_WIDTH = 800                                  # hero.gif width [px]
GIF_FPS = 12
BROWSER_ARGS = ["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"]


def load_demo(name):
    """Import demos/<name>.py as a module (their names start with digits, so `import` can't)."""
    spec = importlib.util.spec_from_file_location(name, REPO / "demos" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def save_png(image_or_figure, path, **savefig_kw):
    """Save a PIL image or a matplotlib figure as PNG, compressed as the optimize-images pre-commit hook would,
    so committing a fresh capture changes nothing (and an unchanged one keeps its bytes)."""
    from tools.optimize_images import optimize_file, previous_bytes

    previous = previous_bytes(path)
    if hasattr(image_or_figure, "savefig"):
        image_or_figure.savefig(path, **savefig_kw)
    else:
        image_or_figure.save(path)
    optimize_file(path, previous)


# ---------------------------------------------------------------------------
# The demos' 3D viewer, rendered in a headless browser
# ---------------------------------------------------------------------------

class ViserCamera:
    """The demos' 3D viewer on one scene, and a headless browser rendering it; no panel or corner axes in captures."""

    def __init__(self, robot, scene, playwright, q_start, q_goal, *, size=(800, 533),
                 position=None, target=None, fov=None):
        from visualization.viser_visualizer import ViserVisualizer

        self.robot, self.size = robot, size
        self.browser = None
        self.viz = ViserVisualizer(urdf_path=str(robot.kinematics.urdf_path), fk=robot.kinematics,
                                   open_browser=False, port=0)
        try:
            self.server = server = self.viz._server
            server.scene.world_axes.visible = False
            scene.draw(self.viz)
            self.viz.add_marker(tuple(robot.fk(q_start)[:3, 3]), color=(0.0, 0.8, 0.8), size=0.025)
            self.viz.set_goal(robot.fk(q_goal))                  # the goal frame (its readout is panel-only)
            self.viz.set_joint_positions(q_start)
            server.initial_camera.position = position or HERO_CAMERA
            server.initial_camera.look_at = target or HERO_TARGET
            server.initial_camera.fov = fov or HERO_FOV
            # Metal on macOS; software WebGL elsewhere, as the older captures used. Offscreen renders omit toasts.
            browser_args = (["--use-angle=metal", "--enable-webgl", "--ignore-gpu-blocklist"]
                            if sys.platform == "darwin" else BROWSER_ARGS)
            self.browser = playwright.chromium.launch(args=[*browser_args, "--force-color-profile=srgb"])
            page = self.browser.new_page(viewport={"width": 2 * size[0], "height": 2 * size[1]},
                                         device_scale_factor=1)
            self.errors = []
            page.on("pageerror", lambda error: self.errors.append(str(error)))
            page.goto(self.viz.url, wait_until="domcontentloaded")
            page.wait_for_selector("canvas")
            page.wait_for_timeout(5000)  # meshes, environment lighting and shaders finish loading
            self.client = next(iter(server.get_clients().values()))
            self.client.camera.position = position or HERO_CAMERA
            self.client.camera.look_at = target or HERO_TARGET
            self.client.camera.fov = fov or HERO_FOV
            page.wait_for_timeout(1000)
        except BaseException:
            self.close()
            raise

    def set_configuration(self, q):
        self.viz.set_joint_positions(q)                         # the arm and its TCP frame, together

    def path(self, name, points, color, *, thickness=7.0, visible=True):
        return self.server.scene.add_line_segments(name, points=np.stack([points[:-1], points[1:]], axis=1),
                                                   colors=color, thickness=thickness, thickness_units="screen",
                                                   visible=visible)

    def shot(self):
        from PIL import Image

        rgba = self.client.get_render(2 * self.size[1], 2 * self.size[0], transport_format="png", timeout=30.0)
        image = Image.fromarray(rgba).convert("RGBA")
        background = Image.new("RGBA", image.size, (247, 249, 252, 255))
        background.alpha_composite(image)
        if self.errors:
            raise RuntimeError("Viewer errors: " + "; ".join(self.errors))
        return background.convert("RGB").resize(self.size, Image.Resampling.LANCZOS)

    def close(self):
        try:
            if self.browser is not None:
                self.browser.close()
        finally:
            self.viz.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


# ---------------------------------------------------------------------------
# 1. Hero GIF + still: demo 00's problem, solved by four planners
# ---------------------------------------------------------------------------
# Demo 00's scene, start, goal and limits, solved by each of the course's own planners (planners/scratch.py) with the
# same seed, then shortened with chapter 06's point shortcuts, rounded corner by corner, and timed with TOPP-RA. The
# scratch planners stop after a fixed number of iterations (OMPL's stop on a time limit), so a rerun draws the same
# paths on any machine. Without the point shortcuts, RRT*'s path loops round behind the base (6.65 rad, 5.37 s on
# seed 1): RRT* stops 50 iterations after its first path, and shortcuts between waypoints alone can't shorten it.

HERO_PLANNERS = ("RRT", "RRT-Connect", "RRT*", "PRM")
HERO_SEED = 1
HERO_MAX_ITERS = {"RRT*": 40000}   # RRT* rewires as it grows: the default 8000 iterations end before it reaches the goal
# How every planner's path is smoothed (core/path_smoothing.smooth_path), with RandomState(0)'s picks.
HERO_SMOOTHING = dict(shortcut_iterations=150, step_size=0.05, shortcuts="points", round_corners=True)
HERO_MP4_CRF = 30                  # x264 quality for the site's video: the home page's byte budget, not looks, sets it
PREVIEW_SPEED = 5                  # the longer motions play at 5x; the shortest motion at real speed
# Okabe-Ito colors (distinguishable with color-blindness), longest motion first; the winner is always green.
RUN_COLORS = [(0, 114, 178), (204, 121, 167), (86, 180, 233)]
WINNER_COLOR = (0, 158, 115)
SOCIAL_PATH_COLOR = (239, 142, 18)    # the link preview's tool path: orange, as on its title card


def _hero_problem(demo):
    """Demo 00's robot, scene and configuration space."""
    from core.robot_model import UR5RobotModel
    from core.state_space import JointStateSpace

    robot = UR5RobotModel(collision_manager=None)
    demo.SCENE.apply_collision(robot)
    return robot, JointStateSpace(robot)


def _fmt_plan_time(seconds: float) -> str:
    """Human-readable wall-clock planning time: ms below 1 s (12 ms, 130 ms, 610 ms), seconds from 1 s up (1.20 s)."""
    if seconds < 1.0:
        return f"{max(1, round(seconds * 1000))} ms"
    return f"{seconds:.2f} s"


def _hero_run(demo, robot, space, name, seed):
    """One planner on demo 00's problem with its own defaults (planners/scratch.py, plus HERO_MAX_ITERS), smoothed
    with HERO_SMOOTHING and timed with demo 00's limits: {name, path, t, trajectory, length, duration, plan_time}, or
    None if it found no path. length is the smoothed path's length in joint space [rad] and raw_length the planner's unsmoothed one; duration is TOPP-RA's motion
    time [s]; plan_time is ScratchPlanner.plan()'s wall-clock compute time [s]."""
    from core.path_smoothing import smooth_path
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    from planners import ScratchPlanner, compute_path_length

    planner = ScratchPlanner(space, name, seed=seed, max_iters=HERO_MAX_ITERS.get(name))
    t0 = time.perf_counter()
    raw = planner.plan(demo.Q_START, demo.Q_GOAL, timeout=120.0)
    plan_time = time.perf_counter() - t0
    if raw is None:
        return None
    path = smooth_path(raw, collision_check=robot.in_collision, joint_limits=robot.joint_limits(),
                       rng=np.random.RandomState(0), **HERO_SMOOTHING)
    t, trajectory = ToppraTimeParameterizer(demo.UR5_VEL_LIMITS, demo.UR5_ACC_LIMITS, n_samples=400).compute(path)
    return dict(name=name, path=path, t=t, trajectory=trajectory, length=compute_path_length(path),
                raw_length=compute_path_length(raw), duration=float(t[-1]), plan_time=plan_time)


def _fmt_length(run) -> str:
    return f"raw {run['raw_length']:.2f} → {run['length']:.2f} rad"


def hero_settings(space) -> str:
    """The settings the hero's planners ran with, read from the planners themselves, and how their paths are smoothed."""
    from core.path_smoothing import POINT_SHORTCUT_REFINE
    from planners.benchmark import planner_settings

    planners = "; ".join(f"{name}: {planner_settings(space, name, 'scratch', max_iters=HERO_MAX_ITERS.get(name))}"
                         for name in HERO_PLANNERS)
    smoothing = (f"each path smoothed with {HERO_SMOOTHING['shortcut_iterations']} point shortcuts (checked every "
                 f"{HERO_SMOOTHING['step_size'] / POINT_SHORTCUT_REFINE:g} rad) and rounded corners")
    return f"{planners}; {smoothing}"


def hero_seeds(demo, seeds):
    """The hero's race on many seeds. Which planner produces the shortest motion on one seed is a property of that
    seed: this is the summary the README's caption gives next to the seed-1 animation. About 10 s per seed."""
    import statistics

    robot, space = _hero_problem(demo)
    print(f"Demo 00's problem, as the hero runs it: {hero_settings(space)}.")
    print("Table cells: TOPP-RA execution time [s] (wall-clock planning time), raw path length [rad]:")
    print(f"{'seed':>4}  " + "  ".join(f"{name:>31}" for name in HERO_PLANNERS) + "  shortest motion")
    shortest = {name: 0 for name in HERO_PLANNERS}
    durations = {name: [] for name in HERO_PLANNERS}
    plan_times = {name: [] for name in HERO_PLANNERS}
    raw_lengths = {name: [] for name in HERO_PLANNERS}
    failed = {name: 0 for name in HERO_PLANNERS}
    for seed in seeds:
        runs = {name: _hero_run(demo, robot, space, name, seed) for name in HERO_PLANNERS}
        solved = {name: run["duration"] for name, run in runs.items() if run is not None}
        winner = min(solved, key=solved.get)
        shortest[winner] += 1
        cells = []
        for name in HERO_PLANNERS:
            run = runs[name]
            if run is None:
                failed[name] += 1
                cells.append(f"{'no path':>31}")
            else:
                durations[name].append(run["duration"])
                plan_times[name].append(run["plan_time"])
                raw_lengths[name].append(run["raw_length"])
                cell = f"{run['duration']:.2f} s ({_fmt_plan_time(run['plan_time'])}), {run['raw_length']:.2f}"
                cells.append(f"{cell:>31}")
        print(f"{seed:>4}  " + "  ".join(cells) + f"  {winner}")
    print(f"Over {len(seeds)} seeds:")
    for name in HERO_PLANNERS:
        print(f"  {name:12s} shortest motion on {shortest[name]:2d}; "
              f"median execution {statistics.median(durations[name]):.2f} s, "
              f"median raw length {statistics.median(raw_lengths[name]):.2f} rad, "
              f"median plan {_fmt_plan_time(statistics.median(plan_times[name]))}"
              + (f"; no path on {failed[name]}" if failed[name] else ""))


def plan_hero(demo):
    """[{name, path, t, trajectory, length, duration, plan_time}] for HERO_PLANNERS on demo 00's problem with HERO_SEED,
    longest motion first, so the shortest motion on this seed (the winner) comes last."""
    robot, space = _hero_problem(demo)
    runs = []
    for name in HERO_PLANNERS:
        run = _hero_run(demo, robot, space, name, HERO_SEED)
        if run is None:
            raise RuntimeError(f"hero: {name} found no path with seed {HERO_SEED}")
        runs.append(run)
    runs.sort(key=lambda run: -run["duration"])
    for run, color in zip(runs, RUN_COLORS + [WINNER_COLOR]):
        run["color"] = color
    runs[-1]["color"] = WINNER_COLOR
    return robot, runs


def _hero_font(size, bold=False):
    """DejaVu Sans from matplotlib, so the labels look the same on every machine."""
    from matplotlib import font_manager
    from PIL import ImageFont

    weight = "bold" if bold else "normal"
    return ImageFont.truetype(font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans",
                                                                                weight=weight)), size)


def _card(draw, box, outline=(203, 213, 225)):
    draw.rounded_rectangle(box, radius=10, fill=(255, 255, 255), outline=outline, width=2)


def _hero_overlay(image, runs, shown, active, winner=False):
    """Labels drawn onto one GIF frame (dark text on white cards: legible in GitHub's light and dark themes).

    Bottom left: the planner now playing, its planning time, execution time, path length and playback speed.
    Top right: the scoreboard so far (`shown` planners), ordered by execution time, with the winner marked once
    `winner` is True."""
    import math

    from PIL import ImageDraw

    draw = ImageDraw.Draw(image)
    ink, grey = (15, 23, 42), (71, 85, 105)
    big, mid, small = _hero_font(19, bold=True), _hero_font(14), _hero_font(13)
    if active is not None:
        run = runs[active]
        title = f"{run['name']}: shortest motion on seed {HERO_SEED}" if winner else run["name"]
        speed = "played at real speed" if winner else f"played at {PREVIEW_SPEED}× speed"
        numbers = f"planning {_fmt_plan_time(run['plan_time'])} · execution {run['duration']:.2f} s · {_fmt_length(run)}"
        width = math.ceil(26 + max(draw.textlength(title, font=big), draw.textlength(numbers, font=mid)) + 14)
        top = image.height - 96
        _card(draw, (12, top, 12 + width, top + 84), outline=run["color"] if winner else (203, 213, 225))
        draw.rectangle((22, top + 11, 28, top + 73), fill=run["color"])
        draw.text((38, top + 8), title, font=big, fill=ink)
        draw.text((38, top + 34), numbers, font=mid, fill=ink)
        draw.text((38, top + 57), speed, font=small, fill=grey)

    rows = [runs[i] for i in shown]
    if rows:
        hdr_font = _hero_font(14)
        bold_row = _hero_font(14, bold=True)
        norm_row = _hero_font(14, bold=False)
        right, top, row_h = image.width - 12, 12, 24
        name_w = math.ceil(max(draw.textlength(r["name"] + "  ✓", font=bold_row) for r in runs)) + 12
        plan_lbl_w = math.ceil(draw.textlength("planning ", font=bold_row))
        plan_val_w = math.ceil(max(draw.textlength(_fmt_plan_time(r["plan_time"]), font=bold_row) for r in runs))
        exec_lbl_w = math.ceil(draw.textlength("execution ", font=bold_row))
        exec_val_w = math.ceil(max(draw.textlength(f"{r['duration']:.2f} s", font=bold_row) for r in runs))
        len_val_w = math.ceil(max(draw.textlength(_fmt_length(r), font=bold_row) for r in runs))
        dot_w = math.ceil(draw.textlength("·", font=bold_row))
        gap = 7
        sep_span = gap + dot_w + gap
        num_w = plan_lbl_w + plan_val_w + sep_span + exec_lbl_w + exec_val_w + sep_span + len_val_w
        header = f"Same problem, seed {HERO_SEED} — ranked by execution time"
        inner_w = max(14 + 14 + 8 + name_w + num_w, math.ceil(draw.textlength(header, font=hdr_font)) + 14)
        left = right - (inner_w + 12)
        _card(draw, (left, top, right, top + 36 + row_h * len(rows) + 6))
        draw.text((left + 14, top + 8), header, font=hdr_font, fill=grey)
        len_right = right - 12
        dot2_x = len_right - len_val_w - gap - dot_w
        exec_right = dot2_x - gap
        exec_lbl_x = exec_right - exec_val_w - exec_lbl_w
        dot1_x = exec_lbl_x - gap - dot_w
        plan_right = dot1_x - gap
        plan_lbl_x = plan_right - plan_val_w - plan_lbl_w
        for k, run in enumerate(rows):
            y = top + 33 + row_h * k
            is_winner = winner and run is runs[-1]
            font = bold_row if is_winner else norm_row
            draw.rectangle((left + 14, y + 4, left + 28, y + 16), fill=run["color"])
            label = run["name"] + ("  ✓" if is_winner else "")
            draw.text((left + 36, y), label, font=font, fill=ink)
            draw.text((plan_lbl_x, y), "planning ", font=font, fill=ink)
            ptime = _fmt_plan_time(run["plan_time"])
            draw.text((plan_right - draw.textlength(ptime, font=font), y), ptime, font=font, fill=ink)
            draw.text((dot1_x, y), "·", font=font, fill=grey)
            draw.text((exec_lbl_x, y), "execution ", font=font, fill=ink)
            eval_s = f"{run['duration']:.2f} s"
            draw.text((exec_right - draw.textlength(eval_s, font=font), y), eval_s, font=font, fill=ink)
            draw.text((dot2_x, y), "·", font=font, fill=grey)
            ltext = _fmt_length(run)
            draw.text((len_right - draw.textlength(ltext, font=font), y), ltext, font=font, fill=ink)
    return image


def _still_palette(image):
    """Compact static captures for the home page's byte budget (the animation has its own palette)."""
    from PIL import Image

    return image.quantize(colors=96, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)


def capture_hero(playwright):
    from PIL import Image

    for binary in ("ffmpeg", "gifsicle"):
        if not shutil.which(binary):
            raise RuntimeError(f"The hero capture needs {binary}; install it before running --only hero.")
    demo = load_demo("00_start_here")
    robot, runs = plan_hero(demo)
    for run in runs:
        print(f"hero: {run['name']:12s} planning {_fmt_plan_time(run['plan_time']):>7s}  "
              f"execution {run['duration']:5.2f} s  {_fmt_length(run)}")
    frames = []  # (unlabelled image, overlay arguments); holds reuse the same image
    with ViserCamera(robot, demo.SCENE, playwright, demo.Q_START, demo.Q_GOAL) as camera:
        lines = [camera.path(f"/tool_paths/{i}", np.array([robot.fk(q)[:3, 3] for q in run["trajectory"]]),
                             run["color"], visible=False) for i, run in enumerate(runs)]

        def play(i, speed, labels, hold_end):
            run = runs[i]
            for ti in np.append(np.arange(0.0, run["duration"], speed / GIF_FPS), run["duration"]):
                q = np.array([np.interp(ti, run["t"], run["trajectory"][:, j]) for j in range(robot.dof())])
                camera.set_configuration(q)
                frames.append((camera.shot(), labels))
            frames.extend([frames[-1]] * round(hold_end * GIF_FPS))

        for i, run in enumerate(runs):
            for j, line in enumerate(lines):
                line.visible = j <= i
                line.thickness = 7.0 if j == i else 1.8
                shade = runs[j]["color"] if j == i else tuple(round(0.4 * c + 0.6 * 247) for c in runs[j]["color"])
                line.colors = np.broadcast_to(np.asarray(shade, dtype=np.uint8), line.colors.shape).copy()
            winner = i == len(runs) - 1
            labels = dict(shown=list(range(i + 1)), active=i, winner=winner)
            if winner:
                camera.set_configuration(demo.Q_START)
                frames.extend([(camera.shot(), labels)] * round(0.6 * GIF_FPS))
            play(i, 1.0 if winner else PREVIEW_SPEED, labels, hold_end=0.6 if winner else 0.3)

    images = [_hero_overlay(shot.copy(), runs, **labels) for shot, labels in frames]
    # The gallery keeps its mid-motion pose; the reduced-motion poster is the winner's last frame.
    winner_frames = [k for k, (_, labels) in enumerate(frames) if labels.get("winner")]
    save_png(_still_palette(frames[winner_frames[len(winner_frames) * 3 // 5]][0]), OUT / "start_here_viser.png")
    # A global palette avoids color flicker. Reserve the labels, paths and TCP axes exactly.
    sample = images[::max(1, len(images) // 12)]
    strip = Image.new("RGB", (GIF_WIDTH, images[0].height * len(sample)))
    for i, image in enumerate(sample):
        strip.paste(image, (0, i * image.height))
    exact = [run["color"] for run in runs] + [(15, 23, 42), (71, 85, 105), (255, 255, 255), (255, 217, 0),
             (255, 0, 0), (0, 255, 0), (0, 0, 255), (0, 204, 204), (240, 190, 0), (255, 100, 0), (247, 249, 252), (0, 0, 0)]
    # GIF delays are whole hundredths: alternate 80/90 ms to preserve real-speed playback at 12 fps.
    ends = [round(100 * (k + 1) / GIF_FPS) * 10 for k in range(len(images))]
    with tempfile.TemporaryDirectory(prefix="hero-") as folder:
        raw = Path(folder) / "hero.gif"
        for colors in (128, 96, 80, 64):
            palette = strip.quantize(colors=colors - len(exact), method=Image.Quantize.MEDIANCUT)
            entries = palette.getpalette()[:(colors - len(exact)) * 3] + [v for color in exact for v in color]
            palette.putpalette(entries + [0] * (768 - len(entries)))
            gif = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in images]
            gif[0].save(raw, save_all=True, append_images=gif[1:], loop=0,
                        duration=np.diff([0] + ends).tolist(), optimize=True, disposal=1)
            subprocess.run(["gifsicle", "-O3", "--careful", str(raw), "-o", str(OUT / "hero.gif")], check=True)
            if (OUT / "hero.gif").stat().st_size <= 1_200_000:
                break
    # The reduced-motion poster uses the animation's palette, as the old capture did, to keep page weight bounded.
    save_png(gif[-1], OUT / "hero_still.png")
    height = images[0].height
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                    "-s", f"{GIF_WIDTH}x{height}", "-r", str(GIF_FPS), "-i", "-",
                    "-vf", f"pad={GIF_WIDTH}:ceil(ih/2)*2:0:0:white", "-movflags", "+faststart",
                    "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", str(HERO_MP4_CRF), "-preset", "veryslow", "-an",
                    str(OUT / "hero.mp4")], input=b"".join(image.tobytes() for image in images), check=True)
    print(f"hero: {len(images)} frames ({len(images) / GIF_FPS:.1f} s), "
          f"{(OUT / 'hero.gif').stat().st_size / 1e6:.2f} MB")


SOCIAL_REMINDER = "remember to re-upload in Settings -> Social preview"


def rebuild_social_preview(playwright):
    """Opt-in only (--social-preview): redraw the frozen link preview from the hero's current winner. GitHub doesn't
    read the file; it shows the copy uploaded in Settings, so the new file must be uploaded there by hand."""
    demo = load_demo("00_start_here")
    robot, runs = plan_hero(demo)
    capture_social(playwright, robot, demo, runs[-1])
    print(f"social preview: {(OUT / 'social-preview.png').relative_to(REPO)} rewritten; update the sha256 in "
          f"tests/test_social_preview.py, and {SOCIAL_REMINDER}.")


def capture_social(playwright, robot, demo, run):
    """The repo's link preview: its left half, the title card, is kept as it is; the right half is `run` (the hero's
    winner) at the goal, with its tool path, seen from the hero's camera."""
    from PIL import Image

    preview = OUT / "social-preview.png"
    card = Image.open(preview).convert("RGB").crop((0, 0, 640, 640))
    with ViserCamera(robot, demo.SCENE, playwright, demo.Q_START, demo.Q_GOAL, size=(640, 640)) as camera:
        camera.path("/tool_path", np.array([robot.fk(q)[:3, 3] for q in run["trajectory"]]), SOCIAL_PATH_COLOR)
        camera.set_configuration(demo.Q_GOAL)
        image = Image.new("RGB", (1280, 640))
        image.paste(card, (0, 0))
        image.paste(camera.shot(), (640, 0))
    save_png(image, preview)


# ---------------------------------------------------------------------------
# 2. Several planners overlaid: demos/05_planners_3d.py
# ---------------------------------------------------------------------------

def capture_planners(playwright):
    from PIL import Image, ImageDraw

    from core.path_smoothing import smooth_path
    from core.state_space import JointStateSpace
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    from planners import OMPL_AVAILABLE, benchmark

    demo = load_demo("05_planners_3d")
    robot = demo.UR5OneTurn(collision_manager=None)  # the demo's planning bounds: one turn per joint
    demo.SCENE.apply_collision(robot)
    space = JointStateSpace(robot)
    q_start = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    q_goal = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
    names = ["RRT-Connect", "RRT*", "KPIECE1", "BKPIECE1"] if OMPL_AVAILABLE else ["RRT-Connect", "RRT*", "PRM"]
    limits = robot.joint_limits()
    shortcuts = np.random.RandomState(0)   # one generator for every planner, as the published capture had
    results = benchmark(
        space, q_start, q_goal, planners=names, n_runs=1, timeout=5.0, seed=1, step_size=None,
        planner_kwargs={n: {"timeout": 4.0 if n in ("RRT", "RRT*") else 5.0} for n in names},
        postprocess=lambda p: smooth_path(p, collision_check=robot.in_collision, shortcut_iterations=200,
                                          joint_limits=limits, rng=shortcuts),
        parameterizer=ToppraTimeParameterizer(np.full(6, 2.0), np.full(6, 1.5)),
        backend="ompl" if OMPL_AVAILABLE else "scratch",
    )
    solved = {n: r for n, r in results.items() if r["success"] and r.get("trajectory") is not None}
    print(f"planners: solved {list(solved)}")

    colors = [(30, 119, 181), (255, 127, 12), (43, 160, 43), (214, 38, 40)]
    with ViserCamera(robot, demo.SCENE, playwright, q_start, q_goal, size=(1200, 700),
                     position=(-1.1, 0.9, 1.1), target=(0.15, 0.1, 0.45), fov=np.radians(45)) as camera:
        for i, (name, result) in enumerate(solved.items()):
            sampled = result["trajectory"][::2]
            if not np.array_equal(sampled[-1], result["trajectory"][-1]):
                sampled = np.vstack([sampled, result["trajectory"][-1]])
            # As before, sample joint-space edges to draw the tool's curved FK path, not Cartesian shortcuts.
            dense = [sampled[0]]
            for a, b in zip(sampled, sampled[1:]):
                n = max(1, int(np.ceil(np.linalg.norm(b - a) / 0.02)))
                dense.extend(a + (b - a) * k / n for k in range(1, n + 1))
            camera.path(f"/tool_paths/{i}", np.array([robot.fk(q)[:3, 3] for q in dense]), colors[i], thickness=5.0)
        image = camera.shot()
    draw = ImageDraw.Draw(image)
    font = _font(22)
    for i, name in enumerate(solved):
        y = 18 + 32 * i
        draw.rectangle([18, y + 8, 52, y + 14], fill=colors[i])
        draw.text((62, y), name, fill=(30, 30, 30), font=font)
    # The gallery displays this at 400 px; 800 px keeps a 2x version without the old oversized PNG.
    save_png(_still_palette(image.resize((800, 467), Image.Resampling.LANCZOS)), OUT / "planners_viser.png")


def _font(size):
    from PIL import ImageFont
    for candidate in ("DejaVuSans.ttf", "/System/Library/Fonts/Helvetica.ttc", "Arial.ttf"):
        try:
            return ImageFont.truetype(candidate, size)
        except OSError:
            continue
    return ImageFont.load_default()


# ---------------------------------------------------------------------------
# 3. Terminal output rendered as an image
# ---------------------------------------------------------------------------

def run(command, cwd=REPO, env=None):
    """Run a command the way a learner would and return what it printed."""
    full_env = {**os.environ, "MPLBACKEND": "Agg", **(env or {})}
    result = subprocess.run(command, cwd=cwd, env=full_env, capture_output=True, text=True, timeout=600)
    lines = (result.stdout + result.stderr).splitlines()
    # OMPL logs its internals to stderr; a learner sees them, but they bury the table in a screenshot.
    return [line for line in lines if not line.startswith(("Info:", "Debug:", "Warning:", "Error:   Random"))]


TERMINAL_COLUMNS = 120


def terminal_image(blocks, path, width_chars=None):
    """Draw [(prompt, output_lines), ...] like a terminal: dark background, monospace."""
    import matplotlib
    matplotlib.use("Agg")
    import textwrap

    import matplotlib.pyplot as plt

    lines = []
    for prompt, output in blocks:
        lines.append(("$ " + prompt, "#7ee787"))
        for line in output:
            # Wrap as a TERMINAL_COLUMNS-wide terminal would, so one long line (demo 05's settings) can't make the
            # image twice as wide as the table and shrink everything when it's shown at a fixed width.
            indent = " " * (len(line) - len(line.lstrip()) + 2)
            wrapped = textwrap.wrap(line, TERMINAL_COLUMNS, subsequent_indent=indent, break_on_hyphens=False) or [""]
            lines += [(part, "#e6edf3") for part in wrapped]
        lines.append(("", "#e6edf3"))
    lines = lines[:-1]
    width_chars = width_chars or max(len(text) for text, _ in lines)
    fig = plt.figure(figsize=(0.083 * width_chars + 0.5, 0.2 * len(lines) + 0.4), dpi=110)
    fig.patch.set_facecolor("#0d1117")
    for i, (text, color) in enumerate(lines):
        if "✗" in text or "FAILED" in text or "Error" in text:
            color = "#ff7b72"
        elif "✓" in text:
            color = "#7ee787"
        fig.text(0.02, 1 - (i + 1) / (len(lines) + 1), text, family="monospace", fontsize=10,
                 color=color, va="center")
    # A few flat colours and anti-aliased text: 256 colours (median cut, no dithering) look
    # the same at half the bytes, which the home page's byte budget needs (tools/site_budget.py).
    from io import BytesIO

    from PIL import Image

    buffer = BytesIO()
    fig.savefig(buffer, format="png", facecolor=fig.get_facecolor())
    image = Image.open(buffer).convert("RGB")
    save_png(image.quantize(colors=256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE), path)
    plt.close(fig)


def capture_terminal():
    py = sys.executable
    table = run([py, "demos/05_compare_planners.py", "--runs", "3"])
    start = next(i for i, line in enumerate(table) if "PLANNER COMPARISON" in line) - 1
    terminal_image([("python demos/05_compare_planners.py --runs 3", table[start:])],
                   OUT / "compare_planners.png")

    # A learner's first try at steer(): a classic bug (the step is not normalized), planted in a
    # throwaway copy of the exercises package so the real exercise file stays untouched.
    with tempfile.TemporaryDirectory() as tmp:
        shutil.copytree(REPO / "exercises", Path(tmp) / "exercises")
        source = (REPO / "exercises" / "solutions" / "ch05_sampling_based_planning.py").read_text()
        buggy = source.replace("return q_near + delta * (step / distance)", "return q_near + delta * step")
        assert buggy != source, "the reference steer() changed; update the planted bug"
        (Path(tmp) / "exercises" / "ch05_sampling_based_planning.py").write_text(buggy)
        failing = run([py, "-m", "exercises", "check", "05"], cwd=tmp,
                      env={"PYTHONPATH": f"{tmp}{os.pathsep}{REPO}"})
        failing = [line.replace(f"{Path(tmp).resolve()}/", "").replace(f"{tmp}/", "") for line in failing]
    passing = run([py, "-m", "exercises", "check", "05", "--solutions"])
    terminal_image([("python -m exercises check 05      # first try", _tidy(failing)),
                    ("python -m exercises check 05      # after the fix", _tidy(passing))],
                   OUT / "exercises_check.png")


def _tidy(lines):
    """Drop pytest's blank padding lines so the image stays compact."""
    return [line for line in lines if line.strip()]


# ---------------------------------------------------------------------------
# 4. demos/10_tracking_controller.py plot
# ---------------------------------------------------------------------------

def capture_controller():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    demo = load_demo("10_tracking_controller")
    t, q_plan = demo.planned_trajectory()
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.6), dpi=110, sharey=True)
    for ax, (title, kwargs) in zip(axes, [("PD + feedforward (default)", dict(feedforward=True)),
                                          ("--no-feedforward", dict(feedforward=False))]):
        q_actual = demo.simulate(*demo.what_the_controller_receives(t, q_plan, 0.0, 0.0),
                                 model_error=0.1, **kwargs)
        error = np.degrees(np.abs(q_actual - q_plan))
        # Joints whose errors are identical share one line: drawn separately, only the last would show, under a
        # legend that lists them all (on this plan joints 2, 3 and 5 move alike).
        groups = []
        for j in range(error.shape[1]):
            same = next((g for g in groups if np.allclose(error[:, g[0]], error[:, j], rtol=0, atol=1e-9)), None)
            groups.append([j]) if same is None else same.append(j)
        for g in groups:
            names = ", ".join(str(j + 1) for j in g)
            ax.plot(t, error[:, g[0]], linewidth=1.5, color=f"C{g[0]}",
                    label=f"joint {names}" if len(g) == 1 else f"joints {names} (the same)")
        ax.set_title(f"{title}: max {error.max():.2f}°")
        ax.set_xlabel("time [s]")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("|actual − planned| [deg]")
    axes[0].legend(fontsize=8, ncol=2, loc="upper left")
    fig.suptitle("demos/10_tracking_controller.py: tracking error per joint", fontsize=11)
    fig.tight_layout()
    save_png(fig, OUT / "tracking_controller.png")
    plt.close(fig)


# Approved elevated goal-side camera, shared by the hero and its unlabelled gallery frame.
HERO_CAMERA = (-1.4726847406395283, 0.9514228600020206, 1.5704836563153397)
HERO_TARGET = (0.034628293490912856, -0.0341279700063447, 0.468985669835402)
HERO_FOV = np.radians(39)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--only", choices=["hero", "planners", "terminal", "controller"])
    parser.add_argument("--hero-seeds", type=int, metavar="N",
                        help="capture nothing: run the hero's planners on seeds 1..N and summarize planning and motion times")
    parser.add_argument("--social-preview", action="store_true",
                        help="only this: rebuild the frozen docs/assets/social-preview.png (then re-upload it in "
                             "Settings -> Social preview)")
    args = parser.parse_args()
    if args.hero_seeds:
        hero_seeds(load_demo("00_start_here"), range(1, args.hero_seeds + 1))
        return
    if args.social_preview:
        if args.only:
            parser.error("--social-preview rebuilds only the social preview; run --only separately")
        from playwright.sync_api import sync_playwright
        with sync_playwright() as playwright:
            rebuild_social_preview(playwright)
        return
    OUT.mkdir(parents=True, exist_ok=True)

    if args.only in (None, "terminal"):
        capture_terminal()
    if args.only in (None, "controller"):
        capture_controller()
    if args.only in (None, "hero", "planners"):
        from playwright.sync_api import sync_playwright
        with sync_playwright() as playwright:
            if args.only in (None, "hero"):
                capture_hero(playwright)
            if args.only in (None, "planners"):
                capture_planners(playwright)
    for path in sorted(OUT.iterdir()):
        print(f"  {path.relative_to(REPO)}  {path.stat().st_size / 1024:.0f} KB")


if __name__ == "__main__":
    main()
