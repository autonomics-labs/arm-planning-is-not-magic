"""The plot palette (visualization/palette.py) is the widgets' palette: the same hex for the same role."""

import re
import subprocess
import sys
from pathlib import Path

from visualization import palette

ROOT = Path(__file__).resolve().parents[1]
WIDGETS = ROOT / "web" / "src" / "widgets"


def _light_var(source: str, name: str) -> str:
    """The light theme's value of a CSS variable: its first definition in the file (the dark one follows it)."""
    return re.search(rf"{re.escape(name)}:\s*(#[0-9a-fA-F]{{6}})", source).group(1).upper()


def test_the_roles_have_the_widgets_colours():
    theme = (WIDGETS / "page-theme.ts").read_text(encoding="utf-8")
    widget_palette = theme[theme.index("export const WIDGET_PALETTE"):]
    assert palette.C_MAIN == _light_var(widget_palette, "--w-accent")
    assert palette.C_HIT == palette.C_OBS_FILL == _light_var(widget_palette, "--w-hit")
    assert palette.C_OBS_EDGE == _light_var(widget_palette, "--w-hit-text")
    assert palette.C_OK == _light_var(widget_palette, "--w-ok")

    stepper = (WIDGETS / "planner-stepper.ts").read_text(encoding="utf-8")
    assert palette.C_MAIN == _light_var(stepper, "--ps-start-tree")
    assert palette.C_ALT == _light_var(stepper, "--ps-goal-tree")
    assert palette.C_PATH == _light_var(stepper, "--ps-path")
    assert f'dot(scene.qStart, 7, "{palette.C_START.lower()}"' in stepper
    assert f'dot(scene.qGoal, 7, "{palette.C_GOAL.lower()}"' in stepper

    assert palette.T_HIT == _light_var(widget_palette, "--w-hit-text")
    assert palette.T_ALT == _light_var((WIDGETS / "ruckig-vs-toppra.ts").read_text(encoding="utf-8"), "--rt-mid")

    smoothing = (WIDGETS / "path-smoothing.ts").read_text(encoding="utf-8")
    assert palette.C_RAW == _light_var(smoothing, "--ps-raw")
    assert "rgba(213, 94, 0, 0.2824)" in smoothing and round(0.2824, 2) == palette.C_OBS_ALPHA


def test_the_palette_is_okabe_ito_and_keeps_yellow_for_the_goal():
    okabe_ito = {"#0072B2", "#E69F00", "#009E73", "#D55E00", "#56B4E9", "#CC79A7", "#F0E442", "#000000"}
    assert {palette.BLUE, palette.ORANGE, palette.GREEN, palette.VERMILLION, palette.SKY, palette.PURPLE,
            palette.YELLOW, palette.BLACK} == okabe_ito
    assert palette.C_GOAL not in palette.SERIES + palette.JOINTS
    assert len(set(palette.SERIES)) == len(palette.SERIES) == 8           # eight IK branches, eight colours


def test_a_notebook_can_import_it_without_plotting_libraries():
    code = "import sys, visualization.palette; print(sorted(m for m in ('matplotlib', 'numpy') if m in sys.modules))"
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=ROOT, check=True)
    assert out.stdout.strip() == "[]"
