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
