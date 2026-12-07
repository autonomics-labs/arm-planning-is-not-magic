"""Tests for deterministic course figure generation (tools/make_figures.py)."""

import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _load_make_figures():
    spec = importlib.util.spec_from_file_location("make_figures", ROOT / "tools" / "make_figures.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_all_committed_figures_exist_and_match_generator(tmp_path):
    """Every figure in tools/make_figures.py exists in docs/figures/ and matches fresh output."""
    mod = _load_make_figures()
    for filename, builder in mod.FIGURES.values():
        committed = mod.DEFAULT_OUT_DIR / filename
        assert committed.exists(), f"Missing committed figure {committed}"
        fresh = tmp_path / filename
        builder(fresh)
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
