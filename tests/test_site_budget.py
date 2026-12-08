"""tools/site_budget.py counts what a reader who goes through the whole page downloads, the same on every run.

The page below has what made the old count flaky on the home page: a big image near the bottom that is still on its
way, on the "slow 4G" profile, when the scroll ends (the old wait for "networkidle" returned at once, because the page
had already been idle once), images far apart down a long page, and a widget that only loads its code in view.
It also has what must NOT be counted (a hidden image, like a live widget's fallback figure) and what must not hang
the run (an image that fails to load). Needs Playwright and Chromium, like the tool itself.
"""

import importlib.util
import io
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SMALL, BIG = (100, 100), (480, 400)        # noise PNGs: ~30 kB and ~576 kB, which gzip can't shrink
SPACER = '<div style="height:3000px"></div>'


def _load(name):
    sys.path.insert(0, str(ROOT / "tools"))
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def tools():
    pytest.importorskip("playwright")
    return _load("site_budget"), _load("static_server")


@pytest.fixture(scope="module")
def browser(tools):
    from playwright.sync_api import Error, sync_playwright

    with sync_playwright() as playwright:
        try:
            browser = playwright.chromium.launch()
        except Error as exc:                                   # Playwright installed, its browser not
            pytest.skip(f"Chromium is not installed for Playwright: {exc}")
        yield browser
        browser.close()


@pytest.fixture(scope="module")
def site(tmp_path_factory):
    """One long page: 4 visible lazy images, a hidden one, a broken one, and a widget defined only when in view."""
    root = tmp_path_factory.mktemp("site")
    np = pytest.importorskip("numpy")
    image = pytest.importorskip("PIL.Image")
    rng = np.random.default_rng(0)

    def noise_png(size):                          # a real PNG (a browser drops bytes it can't decode), incompressible
        out = io.BytesIO()
        image.fromarray(rng.integers(0, 256, (*size[::-1], 3), dtype=np.uint8)).save(out, format="PNG")
        return out.getvalue()

    for name in ("a", "b", "c", "d", "hidden"):
        (root / f"{name}.png").write_bytes(noise_png(SMALL))
    (root / "big.png").write_bytes(noise_png(BIG))               # ~3 s on "slow 4G"
    (root / "widget.js").write_text("customElements.define('cspace-twin', class extends HTMLElement {});\n"
                                    + "// padding\n" * 400)
    images = SPACER.join(f'<p><img src="{name}.png" loading="lazy" width="160" height="120" alt="{name}"></p>'
                         for name in "abcd")
    (root / "index.html").write_text(f"""<!doctype html><html><head><title>t</title></head><body><h1>long page</h1>
{SPACER}{images}{SPACER}
<div hidden><img src="hidden.png" loading="lazy" alt="never shown"></div>
<p><img src="missing.png" loading="lazy" width="16" height="16" alt="broken"></p>{SPACER}
<cspace-twin style="display:block;height:80px"></cspace-twin>{SPACER}
<p><img src="big.png" loading="lazy" width="400" height="300" alt="big, near the end"></p>
<script>
  const host = document.querySelector("cspace-twin");
  const near = new IntersectionObserver((entries) => {{
    if (entries.some((e) => e.isIntersecting)) {{ near.disconnect(); import("./widget.js"); }}
  }});
  near.observe(host);
</script></body></html>""")
    return root


def _measure(tools, browser, site):
    budget, static_server = tools
    server, base = static_server.serve(site, gzip=True)
    try:
        return budget.measure(browser, base, base, budget.PROFILES["mobile"], jump=False)   # bytes only here
    finally:
        server.shutdown()


def test_counts_every_image_a_reader_sees_and_the_widget_code_but_not_hidden_images(tools, browser, site):
    result = _measure(tools, browser, site)
    files = {url.split("/")[-1]: kb for url, kb in result["files_scrolled"]}
    for name in ("a", "b", "c", "d", "big"):                                 # all of them, completely
        assert files.get(f"{name}.png", 0) >= (site / f"{name}.png").stat().st_size / 1024 - 1, files
    assert "widget.js" in files                                               # the widget's code, loaded in view
    assert "hidden.png" not in files                                          # never shown, never downloaded
    assert result["widgets"] == 1


def test_the_count_is_the_same_on_every_run(tools, browser, site):
    totals = [_measure(tools, browser, site)["scrolled_kb"]["total"] for _ in range(3)]
    assert max(totals) - min(totals) <= 1.0, totals


def test_check_refuses_a_site_where_it_finds_no_page(tools, tmp_path, monkeypatch, capsys):
    """A wrong --prefix (or a moved site) used to measure nothing and still print "OK" with --check."""
    site_budget, _ = tools
    (tmp_path / "dev").mkdir()
    (tmp_path / "dev" / "index.html").write_text("<html><body>home</body></html>")
    monkeypatch.setattr(sys, "argv", ["site_budget.py", str(tmp_path), "--prefix", "v9/", "--check"])
    with pytest.raises(SystemExit) as exit_info:
        site_budget.main()
    assert exit_info.value.code == 2
    assert "none of the pages exist" in capsys.readouterr().err


def test_layout_shift_counts_like_web_vitals_and_fails_the_budget_over_0_1(tools):
    budget, _ = tools
    # sessions: shifts under 1 s apart, at most 5 s long; CLS is the largest session's sum
    assert budget.session_cls([]) == 0
    assert round(budget.session_cls([[0, 0.05], [500, 0.04], [3000, 0.2]]), 3) == 0.2     # a gap ends a session
    assert round(budget.session_cls([[t, 0.03] for t in range(0, 6000, 500)]), 3) == 0.3   # 5 s cap: 10 x 0.03
    page = {"scrolled_kb": {"third_party": 0, "widget_js": 1, "own_js": 1, "total": 1}, "has_ur5_viewer": False,
            "widgets": 1, "three_d_files": [], "fallbacks_fetched": [], "cls_reading": 0.0, "cls_jump": 0.0}
    assert budget.check("01_configuration_space/", page) == []
    jumped = budget.check("01_configuration_space/", {**page, "cls_jump": 0.78})
    assert len(jumped) == 1 and "layout shift 0.78 jumping to each widget" in jumped[0]
