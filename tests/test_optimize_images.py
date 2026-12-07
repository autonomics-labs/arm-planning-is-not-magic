"""tools/optimize_images.py squeezes PNGs and notebook plots without changing a single pixel."""

import base64
import importlib.util
import io
import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("oxipng", reason="pyoxipng not installed")
Image = pytest.importorskip("PIL.Image")

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("optimize_images", ROOT / "tools" / "optimize_images.py")
optimize_images = importlib.util.module_from_spec(spec)
spec.loader.exec_module(optimize_images)


def _plot_png() -> bytes:
    """An opaque RGBA image saved without compression, like a quick matplotlib figure."""
    rng = np.random.default_rng(0)
    pixels = np.full((120, 160, 4), 255, dtype=np.uint8)
    pixels[30:90, 20:140, :3] = rng.integers(0, 4, size=(60, 120, 3), dtype=np.uint8) * 60
    out = io.BytesIO()
    Image.fromarray(pixels, "RGBA").save(out, "PNG", compress_level=0)
    return out.getvalue()


def test_png_gets_smaller_with_identical_pixels_and_colour_type():
    before = _plot_png()
    after = optimize_images.optimize_png(before)
    assert len(after) < len(before)
    a, b = Image.open(io.BytesIO(before)), Image.open(io.BytesIO(after))
    assert b.mode == "RGBA"  # never reduced to RGB: make_figures --check compares channels
    assert a.tobytes() == b.tobytes()
    assert optimize_images.optimize_png(after) == after  # idempotent


def test_notebook_only_its_image_strings_change(tmp_path):
    png = base64.b64encode(_plot_png()).decode()
    notebook = {"cells": [
        {"cell_type": "markdown", "metadata": {}, "source": ["# Title"]},
        {"cell_type": "code", "execution_count": 1, "metadata": {}, "source": ["plot()"],
         "outputs": [{"output_type": "display_data", "metadata": {},
                      "data": {"image/png": png + "\n", "text/plain": ["<Figure>"]}}]},
    ], "metadata": {}, "nbformat": 4, "nbformat_minor": 5}
    path = tmp_path / "nb.ipynb"
    path.write_text(json.dumps(notebook, indent=1) + "\n")

    assert optimize_images.main([str(path), "--check"]) == 1  # would shrink, but --check writes nothing
    assert json.loads(path.read_text()) == notebook
    assert optimize_images.main([str(path)]) == 0

    after = json.loads(path.read_text())
    new_png = after["cells"][1]["outputs"][0]["data"].pop("image/png")
    notebook["cells"][1]["outputs"][0]["data"].pop("image/png")
    assert after == notebook
    assert len(new_png) < len(png)
    old_img, new_img = (Image.open(io.BytesIO(base64.b64decode(s))) for s in (png, new_png))
    assert (new_img.mode, new_img.tobytes()) == (old_img.mode, old_img.tobytes())
    assert optimize_images.main([str(path), "--check"]) == 0  # nothing left to gain


def test_other_files_are_left_alone(tmp_path):
    text = tmp_path / "notes.md"
    text.write_text("not an image")
    assert optimize_images.main([str(text), str(tmp_path / "missing.png")]) == 0
    assert text.read_text() == "not an image"


def _load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _hook_would_rewrite(path) -> bool:
    return optimize_images.main(["--check", str(path)]) == 1


def test_make_figures_writes_what_the_hook_would_commit(tmp_path, monkeypatch):
    """Regenerated figures are already optimised: committing them, the optimize-images hook changes nothing."""
    pytest.importorskip("matplotlib")
    make_figures = _load_tool("make_figures")
    filename, builder = make_figures.FIGURES["01"]
    builder(tmp_path / "plain.png")
    monkeypatch.setattr("sys.argv", ["make_figures.py", "--out-dir", str(tmp_path), "--only", "01"])
    assert make_figures.main() == 0
    written = tmp_path / filename
    assert not _hook_would_rewrite(written)
    assert written.stat().st_size < (tmp_path / "plain.png").stat().st_size
    plain, optimised = Image.open(tmp_path / "plain.png"), Image.open(written)
    assert (optimised.mode, optimised.tobytes()) == (plain.mode, plain.tobytes())  # lossless, RGBA kept

    # Regenerating an unchanged figure keeps the committed bytes, however they were compressed: git stays clean.
    committed = io.BytesIO()
    optimised.save(committed, "PNG", compress_level=9)
    written.write_bytes(committed.getvalue())
    assert make_figures.main() == 0
    assert written.read_bytes() == committed.getvalue()


def test_media_tools_write_what_the_hook_would_commit(tmp_path):
    """capture_readme_media (figures and screenshots) and make_social_preview, same promise."""
    plt = pytest.importorskip("matplotlib.pyplot")
    capture = _load_tool("capture_readme_media")
    fig = plt.figure(figsize=(3, 2), dpi=80)
    fig.text(0.1, 0.5, "python -m exercises check 05")
    capture.save_png(fig, tmp_path / "terminal.png")
    plt.close(fig)
    capture.save_png(Image.fromarray(np.asarray(Image.open(io.BytesIO(_plot_png())).convert("RGB"))),
                     tmp_path / "screenshot.png")

    source = tmp_path / "source.png"
    Image.new("RGB", (900, 700), (200, 210, 220)).save(source)
    _load_tool("make_social_preview").make(source, 0, tmp_path / "social.png")

    for name in ("terminal.png", "screenshot.png", "social.png"):
        assert not _hook_would_rewrite(tmp_path / name), name
