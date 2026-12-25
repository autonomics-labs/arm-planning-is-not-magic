"""Tests for deterministic course figure generation (tools/make_figures.py)."""

import importlib.util
import os
from pathlib import Path

import matplotlib
import matplotlib.image
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]


def _load_make_figures():
    spec = importlib.util.spec_from_file_location("make_figures", ROOT / "tools" / "make_figures.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _in_reference_env() -> bool:
    """True when running on the matplotlib/numpy stack that generated docs/figures/*.png.

    Exact pixel equality across matplotlib/numpy/font stacks is fragile (for example,
    Python 3.10 + matplotlib < 3.11 or Docker's numpy<2 stack render contours and tight
    bboxes slightly differently). The dedicated ``figures`` CI job runs
    ``tools/make_figures.py --check`` in the pinned reference environment and serves
    as the authoritative freshness gate.
    """
    if os.environ.get("ARM_CHECK_FIGURES_PIXELS") == "1":
        return True
    mp_ver = tuple(int(p) for p in matplotlib.__version__.split(".")[:2])
    np_major = int(np.__version__.split(".")[0])
    return (3, 11) <= mp_ver < (3, 12) and np_major == 2


@pytest.mark.parametrize("key", list(_load_make_figures().FIGURES), ids=str)   # one test, so one 30 s timeout, per figure
def test_all_committed_figures_exist_and_match_generator(key, tmp_path):
    """Verify the figure exists, builds cleanly, and matches pixels in reference envs."""
    mod = _load_make_figures()
    check_pixels = _in_reference_env()
    filename, builder = mod.FIGURES[key]
    committed = mod.DEFAULT_OUT_DIR / filename
    assert committed.exists(), f"Missing committed figure {committed}"
    fresh = tmp_path / filename
    builder(fresh)
    assert fresh.exists() and fresh.stat().st_size > 0

    img_a = matplotlib.image.imread(committed)
    img_b = matplotlib.image.imread(fresh)
    assert img_a.shape[2:] == img_b.shape[2:], f"Channel mismatch for {filename}"
    assert abs(img_a.shape[0] - img_b.shape[0]) <= 32 and abs(img_a.shape[1] - img_b.shape[1]) <= 32, (
        f"Unexpected image dimensions for {filename}: {img_b.shape} vs {img_a.shape}"
    )
    if check_pixels:
        assert mod._images_match(committed, fresh), f"Figure {filename} is stale — rerun tools/make_figures.py"


def test_make_figures_check_passes_and_detects_drift(tmp_path, monkeypatch):
    """--check returns 0 on fresh outputs and 1 when a figure is missing or corrupted."""
    mod = _load_make_figures()
    sample_key = "01"
    filename, builder = mod.FIGURES[sample_key]
    out_file = tmp_path / filename
    builder(out_file)

    monkeypatch.setattr(
        "sys.argv",
        ["make_figures.py", "--out-dir", str(tmp_path), "--only", sample_key, "--check"],
    )
    assert mod.main() == 0

    out_file.unlink()
    assert mod.main() == 1


def test_the_readme_gallery_shows_thumbnails_of_the_committed_figures(tmp_path):
    """Each README gallery image is GALLERY_WIDTH wide, 256 colors, and the thumbnail of its committed figure."""
    mf = _load_make_figures()
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    for key in mf.GALLERY:
        filename = mf.FIGURES[key][0]
        thumb = mf.GALLERY_DIR / filename
        assert f'src="docs/assets/gallery/{filename}"' in readme and f'src="docs/figures/{filename}"' not in readme
        fresh = tmp_path / filename
        mf.gallery_thumbnail(mf.DEFAULT_OUT_DIR / filename, fresh)
        assert mf._images_match(thumb, fresh), f"{thumb} is stale: run python tools/make_figures.py --only {key}"
        image = matplotlib.image.imread(thumb)
        assert image.shape[1] == mf.GALLERY_WIDTH


def test_figures_written_elsewhere_never_touch_the_committed_gallery(tmp_path, monkeypatch):
    """The README gallery's thumbnails are made from the committed figures only. A figure written to another
    --out-dir (as test_optimize_images does) used to overwrite them: with a thumbnail of a figure rendered by
    whatever matplotlib ran it, which on Python 3.10 differs from the committed one."""
    pytest.importorskip("oxipng")             # writing a figure optimises it, as the pre-commit hook would
    mf = _load_make_figures()
    gallery = tmp_path / "gallery"
    monkeypatch.setattr(mf, "GALLERY_DIR", gallery)
    key = next(k for k in mf.FIGURES if k in mf.GALLERY)
    monkeypatch.setattr("sys.argv", ["make_figures.py", "--out-dir", str(tmp_path / "out"), "--only", key])
    (tmp_path / "out").mkdir()
    assert mf.main() == 0
    assert (tmp_path / "out" / mf.FIGURES[key][0]).exists()
    assert not gallery.exists() or not any(gallery.iterdir())


def test_a_c_space_band_that_crosses_an_edge_is_marked_on_both_edges():
    """-pi and +pi are the same angle: a C-obstacle band that runs off one edge of a C-space figure comes back on the
    opposite one, and the figure marks each such crossing with a matching pair of arrowheads (and says why)."""
    mf = _load_make_figures()
    assert mf._runs(np.array([0, 1, 1, 0, 1], dtype=bool)) == [(1, 2), (4, 4)]
    from tools.export_fixtures import Planar2LinkRobot, cspace_scenes

    T1, T2, occ = mf._cspace_obstacle_grid(Planar2LinkRobot(cspace_scenes()["two_disks"]["obstacles"]), n=220)
    fig, ax = mf.plt.subplots()
    mf._cspace_axes(ax, T1, T2, occ)
    markers = [line for line in ax.lines if line.get_marker() in (">", "^")]
    # Chapter 01's figure: the two tall bands cross theta2 = +-pi, and the right-hand one crosses theta1 = +-pi.
    assert sorted(m.get_marker() for m in markers) == [">", "^", "^"]
    for m in markers:   # one arrowhead on each of the two opposite edges
        xs, ys = m.get_data()
        assert sorted(np.abs(xs if m.get_marker() == ">" else ys)) == pytest.approx([np.pi, np.pi])
    assert "same angle" in mf.WRAP_LABEL
    assert [t.get_text() for t in ax.get_xticklabels()][0] == r"$-\pi$"
    mf.plt.close(fig)


def test_every_figure_text_reaches_12_px_in_the_sites_column(tmp_path):
    """The chapters show a figure across a 688 px column (desktop). _save() refuses a figure whose smallest text would
    show under 12 px there, so every builder above is held to it; a tiny font is caught, a narrow PNG shows 1:1."""
    mf = _load_make_figures()
    assert (mf.SITE_CONTENT_PX, mf.MIN_TEXT_PX) == (688, 12)
    fig, ax = mf.plt.subplots(figsize=(mf.FIG_W, 3))
    ax.set_title("readable")
    assert mf._small_text(fig, png_width=1050) == []          # 9 pt at 150 dpi, shown 1050 -> 688 px: 12.3 px
    ax.text(0.5, 0.5, "tiny", fontsize=7)
    assert mf._small_text(fig, png_width=1050) == ["'tiny' (9.6 px)"]
    assert mf._small_text(fig, png_width=500) == []            # narrower than the column: shown 1:1, 7 pt is 14.6 px
    big, big_ax = mf.plt.subplots(figsize=(11.5, 4))           # the old size: 9 pt text came out at ~8 px
    big_ax.set_title("too wide")
    with pytest.raises(ValueError, match="narrower, not the font bigger"):
        mf._save(big, tmp_path / "big.png")
    mf.plt.close(fig)


def test_the_figures_draw_with_the_one_palette():
    """Every colour a figure uses comes from visualization/palette.py (tests/test_palette.py holds it to the widgets)."""
    import re

    source = (ROOT / "tools" / "make_figures.py").read_text(encoding="utf-8")
    body = source[source.index("def _seg_circle_grid"):]
    assert not re.findall(r'"#[0-9a-fA-F]{6}"', body), "a figure picks a colour outside the palette"
    assert "tab10" not in body and "fontsize=" not in body


def test_every_figure_text_has_4_5_to_1_contrast_on_white():
    """Coloured text (an axis label, a note beside its curve) must stay readable: _save() refuses a figure with text
    under 4.5:1 (WCAG 1.4.3). Orange and vermillion fall short as text; the palette's T_* shades don't."""
    from visualization import palette

    mf = _load_make_figures()
    fig, ax = mf.plt.subplots(figsize=(mf.FIG_W, 3))
    ax.set_title("black is fine")
    ax.text(0.1, 0.5, "dark orange", color=palette.T_ALT)
    ax.text(0.5, 0.5, "dark vermillion", color=palette.T_HIT)
    assert mf._low_contrast_text(fig) == []
    ax.text(0.1, 0.2, "orange", color=palette.C_ALT)
    ax.set_ylabel("vermillion", color=palette.C_HIT)
    assert mf._low_contrast_text(fig) == ["'orange' (2.3:1)", "'vermillion' (3.9:1)"]
    mf.plt.close(fig)
