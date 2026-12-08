#!/usr/bin/env python3
"""Regenerate the README's screenshots and hero GIF from the real code.

Every image the README shows is a capture of this repo running: the Meshcat views come from a headless
Chromium pointed at the same Meshcat server the demos start, and the terminal images are the real output
of the commands they name. Nothing is drawn by hand.

Setup (once):

    pip install -e ".[all]" playwright
    python -m playwright install chromium

Run from the repo root:

    python tools/capture_readme_media.py              # everything -> docs/assets/
    python tools/capture_readme_media.py --only hero  # one item: hero, planners, terminal, controller
    python tools/capture_readme_media.py --hero-seeds 30   # no capture: the hero's race on seeds 1-30, summarized

What it writes to docs/assets/:

    hero.gif                    demo 00's problem (demos/00_start_here.py) solved by RRT-Connect, PRM, RRT and RRT*,
                                each smoothed and timed as the demo does; the fastest plays last, at real speed (Meshcat)
    hero.mp4                    the same animation as a video, which the docs site plays (needs ffmpeg)
    hero_still.png              one frame of it, labels included: the README's reduced-motion fallback
    start_here_meshcat.png      the same frame without the labels
    planners_meshcat.png        demos/05_planners_meshcat.py: several planners' paths overlaid (Meshcat)
    compare_planners.png        terminal output of `python demos/05_compare_planners.py`
    exercises_check.png         terminal output of `python -m exercises check 05`, first with a classic bug
                                planted in a temporary copy (your own exercise file is never touched), then
                                with the reference solution
    tracking_controller.png     the error plot of `python demos/10_tracking_controller.py`

The chapter 01 and chapter 05 images in the README reuse docs/figures/*.png, which tools/make_figures.py
renders from the same code the notebooks run.

Planning and smoothing are seeded, so reruns give the same pictures (OMPL 2.0.1). WebGL runs in software
(SwiftShader), so no GPU is needed.
"""

import argparse
import importlib.util
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "docs" / "assets"
sys.path.insert(0, str(REPO))

VIEW = {"width": 1200, "height": 800}            # browser viewport [CSS px]
SCALE = 1.5                                      # device pixel ratio: sharper crops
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
# Meshcat in a headless browser
# ---------------------------------------------------------------------------

class MeshcatCamera:
    """A Meshcat visualizer plus a headless Chromium looking at it."""

    def __init__(self, viz, playwright, camera_position):
        self.viz = viz
        scene = viz._viz                       # the raw meshcat.Visualizer
        scene["/Axes"].set_property("visible", False)
        scene["/Grid"].set_property("visible", False)
        scene["/Background"].set_property("top_color", [0.95, 0.96, 0.98])
        scene["/Background"].set_property("bottom_color", [0.74, 0.77, 0.82])
        # Meshcat's camera lives in a y-up frame: (x, z_up, -y) in world terms. It orbits the origin.
        scene["/Cameras/default/rotated/<object>"].set_property("position", list(camera_position))
        self.browser = playwright.chromium.launch(args=BROWSER_ARGS)
        self.page = self.browser.new_page(viewport=VIEW, device_scale_factor=SCALE)
        self.page.goto(viz.url)
        self.page.wait_for_timeout(4000)                                   # three.js + URDF meshes load
        self.page.add_style_tag(content=".dg { display: none !important; }")  # hide the controls panel

    def shot(self, path=None, settle_ms=120):
        """Screenshot after Meshcat has applied the latest updates."""
        self.page.wait_for_timeout(settle_ms)
        return self.page.screenshot(path=path)

    def close(self):
        self.browser.close()


def png_to_image(data, crop):
    """Decode a screenshot and crop it; `crop` is (left, top, right, bottom) in CSS pixels."""
    from io import BytesIO

    from PIL import Image
    return Image.open(BytesIO(data)).convert("RGB").crop(tuple(round(c * SCALE) for c in crop))


# ---------------------------------------------------------------------------
# 1. Hero GIF + still: demo 00's problem, solved by four planners
# ---------------------------------------------------------------------------
# Demo 00's scene, start, goal and limits, solved by each of the course's own planners (planners/scratch.py) with the
# same seed, then smoothed and timed exactly as demo 00 does. The scratch planners stop after a fixed number of
# iterations (OMPL's stop on a time limit), so a rerun draws the same paths on any machine.

HERO_PLANNERS = ("RRT", "RRT-Connect", "RRT*", "PRM")
HERO_SEED = 1
HERO_MAX_ITERS = {"RRT*": 40000}   # RRT* rewires as it grows: the default 8000 iterations end before it reaches the goal
HERO_MP4_CRF = 30                  # x264 quality for the site's video: the home page's byte budget, not looks, sets it
PREVIEW_SPEED = 5                  # the slower planners play at 5x; the winner at real speed
# Okabe-Ito colors (distinguishable with color-blindness), slowest first; the winner is always green.
RUN_COLORS = [(0, 114, 178), (204, 121, 167), (86, 180, 233)]
WINNER_COLOR = (0, 158, 115)


def _hero_problem(demo):
    """Demo 00's robot, scene and configuration space."""
    from core.robot_model import UR5RobotModel
    from core.state_space import JointStateSpace

    robot = UR5RobotModel(collision_manager=None)
    demo.SCENE.apply_collision(robot)
    return robot, JointStateSpace(robot)


def _hero_run(demo, robot, space, name, seed):
    """One planner on demo 00's problem with its own defaults (planners/scratch.py, plus HERO_MAX_ITERS), smoothed
    and timed as the demo does: {name, path, t, trajectory, length, duration}, or None if it found no path. Length
    is the smoothed path's length in joint space [rad]; duration is TOPP-RA's."""
    from core.path_smoothing import smooth_path
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    from planners import ScratchPlanner, compute_path_length

    raw = ScratchPlanner(space, name, seed=seed, max_iters=HERO_MAX_ITERS.get(name)).plan(
        demo.Q_START, demo.Q_GOAL, timeout=120.0)
    if raw is None:
        return None
    path = smooth_path(raw, collision_check=robot.in_collision, shortcut_iterations=150,
                       joint_limits=robot.joint_limits(),
                       rng=np.random.RandomState(0))             # the picks the published hero was made with
    t, trajectory = ToppraTimeParameterizer(demo.UR5_VEL_LIMITS, demo.UR5_ACC_LIMITS, n_samples=400).compute(path)
    return dict(name=name, path=path, t=t, trajectory=trajectory, length=compute_path_length(path),
                duration=float(t[-1]))


def hero_settings(space) -> str:
    """The settings the hero's planners ran with, read from the planners themselves."""
    from planners.benchmark import planner_settings

    return "; ".join(f"{name}: {planner_settings(space, name, 'scratch', max_iters=HERO_MAX_ITERS.get(name))}"
                     for name in HERO_PLANNERS)


def hero_seeds(demo, seeds):
    """The hero's race on many seeds. Which planner is fastest on one seed is a property of that seed: this is the
    summary the README's caption gives next to the seed-1 animation. About 10 s per seed."""
    import statistics

    robot, space = _hero_problem(demo)
    print(f"Demo 00's problem, as the hero runs it: {hero_settings(space)}.")
    print(f"{'seed':>4}  " + "  ".join(f"{name:>11}" for name in HERO_PLANNERS) + "  fastest")
    fastest = {name: 0 for name in HERO_PLANNERS}
    durations = {name: [] for name in HERO_PLANNERS}
    failed = {name: 0 for name in HERO_PLANNERS}
    for seed in seeds:
        runs = {name: _hero_run(demo, robot, space, name, seed) for name in HERO_PLANNERS}
        solved = {name: run["duration"] for name, run in runs.items() if run is not None}
        winner = min(solved, key=solved.get)
        fastest[winner] += 1
        for name, run in runs.items():
            if run is None:
                failed[name] += 1
            else:
                durations[name].append(run["duration"])
        print(f"{seed:>4}  " + "  ".join(f"{solved[name]:>9.2f} s" if name in solved else f"{'no path':>11}"
                                         for name in HERO_PLANNERS) + f"  {winner}")
    print(f"Over {len(seeds)} seeds:")
    for name in HERO_PLANNERS:
        print(f"  {name:12s} fastest on {fastest[name]:2d}; median {statistics.median(durations[name]):.2f} s"
              + (f"; no path on {failed[name]}" if failed[name] else ""))


def plan_hero(demo):
    """[{name, path, t, trajectory, length, duration}] for HERO_PLANNERS on demo 00's problem with HERO_SEED, slowest
    first, so the fastest on this seed (the winner) comes last."""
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


def _draw_tube(scene, name, points, color, radius=0.006, every=0.015):
    """A path as a chain of thin cylinders: WebGL draws every line 1 px wide, too thin to see in an 800 px GIF."""
    import meshcat.geometry as g

    keep = [points[0]]
    for p in points[1:]:
        if np.linalg.norm(p - keep[-1]) >= every:
            keep.append(p)
    keep.append(points[-1])
    material = g.MeshLambertMaterial(color=int("%02x%02x%02x" % color, 16))
    for i, (a, b) in enumerate(zip(keep[:-1], keep[1:])):
        d = b - a
        length = float(np.linalg.norm(d))
        if length < 1e-6:
            continue
        y = d / length                                             # Meshcat's cylinder runs along its y axis
        x = np.cross(y, [0.0, 0.0, 1.0] if abs(y[2]) < 0.9 else [1.0, 0.0, 0.0])
        x /= np.linalg.norm(x)
        T = np.eye(4)
        T[:3, :3] = np.column_stack([x, y, np.cross(x, y)])
        T[:3, 3] = (a + b) / 2
        scene[f"{name}/{i}"].set_object(g.Cylinder(length + radius, radius), material)
        scene[f"{name}/{i}"].set_transform(T)


def _draw_faint_line(scene, name, points, color):
    import meshcat.geometry as g

    material = g.LineBasicMaterial(color=int("%02x%02x%02x" % color, 16), transparent=True, opacity=0.8)
    scene[name].set_object(g.Line(g.PointsGeometry(points.T.astype(np.float32)), material))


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

    Bottom left: the planner now playing, its numbers and the playback speed. Top right: the scoreboard so far
    (`shown` planners), the winner marked once `winner` is True."""
    from PIL import ImageDraw

    draw = ImageDraw.Draw(image)
    ink, grey = (15, 23, 42), (71, 85, 105)
    big, mid, small = _hero_font(26, bold=True), _hero_font(19), _hero_font(15)
    if active is not None:
        run = runs[active]
        title = f"{run['name']}: fastest on seed {HERO_SEED}" if winner else run["name"]
        speed = "real speed" if winner else f"{PREVIEW_SPEED}× speed"
        numbers = f"{run['length']:.2f} rad path, {run['duration']:.2f} s"
        width = 28 + max(draw.textlength(title, font=big), draw.textlength(numbers, font=mid)) + 16
        top = image.height - 112
        _card(draw, (12, top, 12 + width, top + 100), outline=run["color"] if winner else (203, 213, 225))
        draw.rectangle((24, top + 14, 30, top + 86), fill=run["color"])
        draw.text((40, top + 8), title, font=big, fill=ink)
        draw.text((40, top + 42), numbers, font=mid, fill=ink)
        draw.text((40, top + 68), speed, font=small, fill=grey)

    rows = [runs[i] for i in shown]
    if rows:
        right, top, row_h = image.width - 12, 12, 26
        name_w, num_w = 120, 150
        left = right - (16 + 14 + 8 + name_w + num_w + 12)
        _card(draw, (left, top, right, top + 40 + row_h * len(rows) + 6))
        draw.text((left + 14, top + 9), "Same problem, seed 1", font=small, fill=grey)
        for k, run in enumerate(rows):
            y = top + 36 + row_h * k
            is_winner = winner and run is runs[-1]
            font = _hero_font(17, bold=is_winner)
            draw.rectangle((left + 14, y + 6, left + 28, y + 18), fill=run["color"])
            label = run["name"] + ("  ✓" if is_winner else "")
            draw.text((left + 36, y), label, font=font, fill=ink)
            text = f"{run['length']:.2f} rad  {run['duration']:.2f} s"
            draw.text((right - 12 - draw.textlength(text, font=font), y), text, font=font, fill=ink)
    return image


def capture_hero(playwright):
    import meshcat.transformations as tf
    from PIL import Image

    from visualization.meshcat_visualizer import MeshcatVisualizer

    demo = load_demo("00_start_here")
    robot, runs = plan_hero(demo)
    fk = robot.kinematics
    for run in runs:
        print(f"hero: {run['name']:12s} {run['length']:5.2f} rad  {run['duration']:5.2f} s")

    with MeshcatVisualizer(open_browser=False, fk=fk) as viz:
        demo.SCENE.draw(viz)
        scene = viz._viz
        scene.set_transform(tf.translation_matrix([0.0, 0.0, -HERO_DROP]))
        viz.add_marker(tuple(fk.forward_kinematics(demo.Q_START)[:3, 3]), color=(0.0, 0.8, 0.8), size=0.03)
        viz.add_marker(tuple(fk.forward_kinematics(demo.Q_GOAL)[:3, 3]), color=(1.0, 0.85, 0.0), size=0.03)
        for i, run in enumerate(runs):
            points = viz.tool_path(run["trajectory"])          # the tool's true path, through FK of the motion
            _draw_tube(scene, f"hero/tube/{i}", points, run["color"])
            _draw_faint_line(scene, f"hero/line/{i}", points, run["color"])
            scene[f"hero/tube/{i}"].set_property("visible", False)
            scene[f"hero/line/{i}"].set_property("visible", False)
        camera = MeshcatCamera(viz, playwright, camera_position=HERO_CAMERA)
        frames = []                                    # (cropped screenshot, overlay arguments)

        def show(i, *, tube):
            scene[f"hero/tube/{i}"].set_property("visible", tube)
            scene[f"hero/line/{i}"].set_property("visible", not tube)

        def play(i, speed, labels, hold_end=0.0):
            run = runs[i]
            for ti in np.append(np.arange(0.0, run["duration"], speed / GIF_FPS), run["duration"]):
                viz.set_joint_positions(np.array([np.interp(ti, run["t"], run["trajectory"][:, j])
                                                  for j in range(6)]))
                frames.append((png_to_image(camera.shot(), HERO_CROP), labels))
            frames.extend([frames[-1]] * round(hold_end * GIF_FPS))

        try:
            *slower, winner = range(len(runs))
            for i in slower:                                       # 1. each planner in turn, fast-forwarded
                show(i, tube=True)
                play(i, PREVIEW_SPEED, dict(shown=list(range(i + 1)), active=i), hold_end=0.3)
                show(i, tube=False)
            show(winner, tube=True)                                # 2. the winner, at real speed
            labels = dict(shown=list(range(len(runs))), active=winner, winner=True)
            viz.set_joint_positions(demo.Q_START)
            frames.extend([(png_to_image(camera.shot(), HERO_CROP), labels)] * round(0.6 * GIF_FPS))
            play(winner, 1.0, labels, hold_end=0.6)
        finally:
            camera.close()

    height = round(GIF_WIDTH * frames[0][0].height / frames[0][0].width)
    resized = {}
    images = []
    for shot, labels in frames:
        if id(shot) not in resized:
            resized[id(shot)] = shot.resize((GIF_WIDTH, height), Image.LANCZOS)
        images.append(_hero_overlay(resized[id(shot)].copy(), runs, **labels))

    # One palette for every frame, from frames across the whole GIF: the shaded meshes need many greys, and a palette
    # from a single frame turns the arm pink-brown wherever the lighting differs. The label colors go in exactly, or
    # the median cut merges a small swatch into a grey.
    sample = images[::max(1, len(images) // 10)]
    strip = Image.new("RGB", (GIF_WIDTH, height * len(sample)))
    for i, image in enumerate(sample):
        strip.paste(image, (0, i * height))
    palette = strip.quantize(colors=256 - 8, method=Image.Quantize.MEDIANCUT)
    exact = [c for run in runs for c in run["color"]] + [15, 23, 42, 71, 85, 105, 255, 255, 255, 255, 217, 0]
    palette.putpalette(palette.getpalette()[:(256 - 8) * 3] + exact)   # 4 paths, 2 inks, white, the goal
    gif = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in images]
    # Two stills of the winner past halfway, every path drawn: with the labels (the README's click target, its
    # reduced-motion fallback and the site video's poster) and without (chapter 02's viewer fallback, the social card).
    # Both in the GIF's palette: they look exactly like its frames, at a quarter of the bytes of full color (the home
    # page has a weight budget, tools/site_budget.py).
    winner_frames = [k for k, (_, labels) in enumerate(frames) if labels.get("winner")]
    k = winner_frames[len(winner_frames) * 3 // 5]
    save_png(gif[k], OUT / "hero_still.png")
    save_png(resized[id(frames[k][0])].quantize(palette=palette, dither=Image.Dither.NONE),
             OUT / "start_here_meshcat.png")
    # GIF frame times are whole hundredths of a second: 83 ms per frame would be stored as 80 ms and play 4 % fast.
    # Alternating 80 and 90 ms keeps every frame within 10 ms of its real time, so "real speed" is real speed.
    ends = [round(100 * (k + 1) / GIF_FPS) * 10 for k in range(len(gif))]
    gif[0].save(OUT / "hero.gif", save_all=True, append_images=gif[1:], loop=0,
                duration=np.diff([0] + ends).tolist(), optimize=True, disposal=1)
    print(f"hero: {len(gif)} frames ({len(gif) / GIF_FPS:.1f} s), "
          f"{(OUT / 'hero.gif').stat().st_size / 1e6:.2f} MB")
    # The docs site plays hero.mp4 instead: about a ninth of the GIF's bytes. Encoded from the full-color frames at a
    # constant GIF_FPS, so it has neither the GIF's palette nor its rounded frame times.
    if shutil.which("ffmpeg"):
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                        "-s", f"{GIF_WIDTH}x{height}", "-r", str(GIF_FPS), "-i", "-",
                        "-vf", f"pad={GIF_WIDTH}:ceil(ih/2)*2:0:0:white", "-movflags", "+faststart",
                        "-pix_fmt", "yuv420p", "-c:v", "libx264", "-crf", str(HERO_MP4_CRF), "-preset", "veryslow", "-an",
                        str(OUT / "hero.mp4")], input=b"".join(image.tobytes() for image in images), check=True)
    else:
        print("hero: ffmpeg not found, so docs/assets/hero.mp4 (the site's copy of the GIF) was NOT updated")


# ---------------------------------------------------------------------------
# 2. Several planners overlaid: demos/05_planners_meshcat.py
# ---------------------------------------------------------------------------

def capture_planners(playwright):
    from PIL import ImageDraw

    from core.path_smoothing import smooth_path
    from core.state_space import JointStateSpace
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    from planners import OMPL_AVAILABLE, benchmark
    from visualization.meshcat_visualizer import MeshcatVisualizer

    demo = load_demo("05_planners_meshcat")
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

    fk = robot.kinematics
    with MeshcatVisualizer(open_browser=False, fk=fk) as viz:
        demo.SCENE.draw(viz)
        viz.visualize_configuration(q_start)
        viz.visualize_multi_planner_trajectories(solved, show_labels=False, line_width=4, sample_every=2)
        camera = MeshcatCamera(viz, playwright, camera_position=PLANNERS_CAMERA)
        try:
            image = png_to_image(camera.shot(settle_ms=600), PLANNERS_CROP)
        finally:
            camera.close()

    # A legend in the planners' line colors (MeshcatVisualizer draws planner i in _PLANNER_COLORS[i]).
    draw = ImageDraw.Draw(image)
    font = _font(22)
    for i, name in enumerate(solved):
        color = tuple(int(255 * c) for c in viz._PLANNER_COLORS[i % len(viz._PLANNER_COLORS)][:3])
        y = 18 + 32 * i
        draw.rectangle([18, y + 8, 52, y + 14], fill=color)
        draw.text((62, y), name, fill=(30, 30, 30), font=font)
    save_png(image, OUT / "planners_meshcat.png")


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


def terminal_image(blocks, path, width_chars=None):
    """Draw [(prompt, output_lines), ...] like a terminal: dark background, monospace."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lines = []
    for prompt, output in blocks:
        lines.append(("$ " + prompt, "#7ee787"))
        lines += [(line, "#e6edf3") for line in output]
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
    save_png(fig, path, facecolor=fig.get_facecolor())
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
        ax.plot(t, error, linewidth=1.5)
        ax.set_title(f"{title}: max {error.max():.2f}°")
        ax.set_xlabel("time [s]")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("|actual − planned| [deg]")
    axes[0].legend([f"joint {j + 1}" for j in range(6)], fontsize=8, ncol=3, loc="upper left")
    fig.suptitle("demos/10_tracking_controller.py: tracking error per joint", fontsize=11)
    fig.tight_layout()
    save_png(fig, OUT / "tracking_controller.png")
    plt.close(fig)


# Camera positions (Meshcat's y-up frame) and crops (left, top, right, bottom, CSS px) for these scenes.
# Demo 00's tool goes OVER the slab and pillar. Seen from the front or from above, that arc is projected onto
# the slab and looks like it passes through it, so the hero looks along the slab from the side, where the
# clearance above the obstacles is visible. Meshcat's camera always aims at the origin (the robot's base), and the
# slower planners' paths loop up to a metre above it: HERO_DROP lowers the whole scene so the camera aims at the
# middle of the paths instead.
HERO_CAMERA = (0.99, 0.645, -0.315)
HERO_DROP = 0.42                                 # [m]
HERO_CROP = (238, 100, 988, 600)
PLANNERS_CAMERA = (1.35, 1.3, 0.95)
PLANNERS_CROP = (250, 20, 1050, 487)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--only", choices=["hero", "planners", "terminal", "controller"])
    parser.add_argument("--hero-seeds", type=int, metavar="N",
                        help="capture nothing: race the hero's planners on seeds 1..N and print who is fastest")
    args = parser.parse_args()
    if args.hero_seeds:
        hero_seeds(load_demo("00_start_here"), range(1, args.hero_seeds + 1))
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
