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

What it writes to docs/assets/:

    hero.gif                    demos/00_start_here.py: the UR5 swinging around the three obstacles (Meshcat)
    start_here_meshcat.png      one mid-motion frame of the same scene, full size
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
# 1. Hero GIF + mid-motion screenshot: demos/00_start_here.py
# ---------------------------------------------------------------------------

def plan_start_here(demo):
    """The same pipeline as demos/00_start_here.py: plan, smooth, time. Seeded."""
    from core.path_smoothing import smooth_path
    from core.robot_model import UR5RobotModel
    from core.state_space import JointStateSpace
    from parameterization.toppra_parameterization import ToppraTimeParameterizer
    from planners import OMPL_AVAILABLE, ScratchPlanner

    robot = UR5RobotModel(collision_manager=None)
    demo.SCENE.apply_collision(robot)
    space = JointStateSpace(robot)
    if OMPL_AVAILABLE:
        from planners import OMPLPlanner
        planner = OMPLPlanner(space, "RRT-Connect", seed=1)
    else:
        planner = ScratchPlanner(space, "RRT-Connect", seed=1)
    raw = planner.plan(demo.Q_START, demo.Q_GOAL, timeout=20.0)
    np.random.seed(0)                                          # shortcutting is randomized
    path = smooth_path(raw, collision_check=robot.in_collision, shortcut_iterations=150,
                       joint_limits=robot.joint_limits())
    t, trajectory = ToppraTimeParameterizer(demo.UR5_VEL_LIMITS, demo.UR5_ACC_LIMITS,
                                            n_samples=400).compute(path)
    return robot, path, t, trajectory


def capture_hero(playwright):
    from PIL import Image

    from visualization.meshcat_visualizer import MeshcatVisualizer

    demo = load_demo("00_start_here")
    robot, path, t, trajectory = plan_start_here(demo)
    fk = robot.kinematics
    print(f"hero: trajectory {t[-1]:.2f} s, {len(trajectory)} samples")

    with MeshcatVisualizer(open_browser=False, fk=fk) as viz:
        demo.SCENE.draw(viz)
        # Draw the motion the arm really executes: FK of the timed trajectory, densified in joint space.
        viz.visualize_path(trajectory, color=(1.0, 0.6, 0.0), line_width=4, show_waypoints=False)
        viz.add_marker(tuple(fk.forward_kinematics(demo.Q_START)[:3, 3]), color=(0.0, 0.8, 0.8), size=0.03)
        viz.add_marker(tuple(fk.forward_kinematics(demo.Q_GOAL)[:3, 3]), color=(1.0, 0.85, 0.0), size=0.03)
        camera = MeshcatCamera(viz, playwright, camera_position=HERO_CAMERA)
        try:
            # Real-time playback at GIF_FPS, with a short pause at each end so the loop reads well.
            times = np.arange(0.0, t[-1], 1.0 / GIF_FPS)
            frames = []
            for k, ti in enumerate(times):
                q = np.array([np.interp(ti, t, trajectory[:, j]) for j in range(6)])
                viz.set_joint_positions(q)
                frames.append(png_to_image(camera.shot(), HERO_CROP))
                if k == len(times) // 2:
                    save_png(frames[-1], OUT / "start_here_meshcat.png")
            viz.set_joint_positions(trajectory[-1])
            frames.append(png_to_image(camera.shot(), HERO_CROP))
        finally:
            camera.close()

    hold = int(0.8 * GIF_FPS)
    frames = [frames[0]] * hold + frames + [frames[-1]] * hold
    height = round(GIF_WIDTH * frames[0].height / frames[0].width)
    frames = [f.resize((GIF_WIDTH, height), Image.LANCZOS) for f in frames]
    # One palette for every frame, from frames across the whole swing: the shaded meshes need many greys,
    # and a palette from a single frame turns the arm pink-brown wherever the lighting differs.
    sample = frames[::max(1, len(frames) // 8)]
    strip = Image.new("RGB", (frames[0].width, frames[0].height * len(sample)))
    for i, f in enumerate(sample):
        strip.paste(f, (0, i * f.height))
    palette = strip.quantize(colors=256, method=Image.Quantize.MEDIANCUT)
    gif = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    gif[0].save(OUT / "hero.gif", save_all=True, append_images=gif[1:], loop=0,
                duration=round(1000 / GIF_FPS), optimize=True, disposal=1)
    print(f"hero: {len(gif)} frames ({len(gif) / GIF_FPS:.1f} s)")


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
    np.random.seed(0)
    results = benchmark(
        space, q_start, q_goal, planners=names, n_runs=1, timeout=5.0, seed=1, step_size=None,
        planner_kwargs={n: {"timeout": 4.0 if n in ("RRT", "RRT*") else 5.0} for n in names},
        postprocess=lambda p: smooth_path(p, collision_check=robot.in_collision, shortcut_iterations=200,
                                          joint_limits=limits),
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
# clearance above the obstacles is visible.
HERO_CAMERA = (1.1, 0.72, -0.35)
HERO_CROP = (360, 0, 1020, 440)
PLANNERS_CAMERA = (1.35, 1.3, 0.95)
PLANNERS_CROP = (250, 20, 1050, 487)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--only", choices=["hero", "planners", "terminal", "controller"])
    args = parser.parse_args()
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
