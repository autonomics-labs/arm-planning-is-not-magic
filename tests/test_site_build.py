"""The docs-site build steps (tools/site_prep.py before the engine, tools/site_post.py after it).

site_prep turns the GitHub-first repo into plain Markdown any engine can build: links re-pointed, GitHub-style lists
and alerts translated, notebooks converted with their plots. site_post finishes the HTML.
"""

import importlib.util
import json
import re
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"


def _load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


prep = _load("site_prep")
post = _load("site_post")
normalize = prep._normalize_lists


# --- lists: GitHub-style lists become lists Python-Markdown reads -------------
def test_two_space_nesting_becomes_four():
    text = "- **Prerequisites:**\n  - Python;\n  - NumPy.\n- **Time:** about 6 h"
    assert normalize(text) == "- **Prerequisites:**\n    - Python;\n    - NumPy.\n- **Time:** about 6 h"


def test_a_list_right_after_a_paragraph_gets_a_blank_line():
    assert normalize("Where:\n- a\n- b") == "Where:\n\n- a\n- b"


def test_four_space_lists_and_plain_text_are_left_alone():
    text = "Intro.\n\n- a\n    - b\n- c\n\nAfter."
    assert normalize(text) == text


def test_a_fence_inside_an_item_moves_to_four_spaces_and_keeps_the_code_indent():
    text = "1. Open the file.\n2. Run:\n\n   ```python\n   if x:\n       y()\n   ```\n\n3. Done."
    out = normalize(text).split("\n")
    assert out[3:7] == ["    ```python", "    if x:", "        y()", "    ```"]


def test_code_fences_and_quotes_are_never_touched():
    text = "```text\n- not\n  - a list\n```\n\n> 1. **Change:** x\n>   - quoted"
    assert normalize(text) == text


def test_display_math_is_not_a_list():
    text = "Text.\n$$\n- x + y\n$$\nMore."
    assert normalize(text) == text


# --- maths: written the way GitHub leaves alone, turned back into what the site renders ----------------------------
def test_github_math_becomes_the_dollars_arithmatex_renders():
    text = ("Turn $`q_1`$ by $`\\pi`$, not `$`HOME`:\n\n```math\nT = \\begin{bmatrix} R & p \\\\ 0 & 1 \\end{bmatrix}\n```\n"
            "\n```python\nx = '$`y`$'\n```\n\n- item\n\n    ```math\n    \\|v\\|\n    ```")
    assert prep._github_math(text) == (
        "Turn $q_1$ by $\\pi$, not `$`HOME`:\n\n$$\nT = \\begin{bmatrix} R & p \\\\ 0 & 1 \\end{bmatrix}\n$$\n"
        "\n```python\nx = '$`y`$'\n```\n\n- item\n\n    $$\n    \\|v\\|\n    $$")


def _math_outside_githubs_forms(text: str) -> list:
    """Formulas GitHub's Markdown would get to first: $$ ... $$ and $...$ outside code (arithmatex's inline rule)."""
    found, fence = [], None
    for number, line in enumerate(text.split("\n"), 1):
        match = prep._FENCE.match(line)
        if fence:
            fence = None if match and match.group(2).startswith(fence) and not match.group(3).strip() else fence
            continue
        if match:
            fence = match.group(2)
            continue
        prose = re.sub(r"(`+).+?\1", "", prep._CODE_MATH.sub("", line))
        if "$$" in prose or re.search(r"(?<!\\)\$(?!\s)(?:\\.|[^\\$])+?(?<!\s)\$", prose):
            found.append(f"{number}: {line.strip()[:80]}")
    return found


def test_the_chapters_write_their_maths_the_way_github_renders_it():
    """In $$ ... $$ and $...$, GitHub's Markdown runs before its maths renderer: it eats the backslash of \\, \\; \\|
    \\{ \\} and \\\\ (a matrix loses its rows), and pairs of _ or * become italics. A ```math fence and $`...`$ reach the
    renderer as written, and the GitHub app, which renders no maths, shows them as code instead of mangling them.
    Two more things GitHub gets wrong, seen on github.com: a \\\\ at the end of a line inside a ```math fence gains a
    third backslash (start the next row with \\\\ instead), and a fence inside a list item that has inline maths shows
    as code (so display maths stays at the top level). GitHub refuses \\operatorname, which KaTeX accepts."""
    problems = []
    root = TOOLS.parent
    for page in sorted(root.glob("docs/*.md")) + [root / "README.md", root / "exercises" / "README.md"]:
        text = page.read_text(encoding="utf-8")
        problems += [f"{page.name}:{where} (write $`...`$ or a ```math fence)" for where in _math_outside_githubs_forms(text)]
        fences = re.findall(r"^( *)```math\n(.*?)^ *```$", text, flags=re.M | re.S)
        problems += [f"{page.name}: an indented ```math fence" for indent, _ in fences if indent]
        problems += [f"{page.name}: a ```math line ends in \\\\" for _, tex in fences if re.search(r"\\\\$", tex, re.M)]
        prose_and_maths = re.sub(r"^ *(`{3,}|~{3,})(?!math).*?^ *\1 *$", "", text, flags=re.M | re.S)  # not in code
        problems += [f"{page.name}: \\operatorname" for _ in re.findall(r"\\operatorname\b", prose_and_maths)]
    assert not problems, "\n".join(problems)


def test_an_ordered_list_not_starting_at_1_does_not_interrupt_a_paragraph():
    text = "The robot moved\n2. that is, twice."
    assert normalize(text) == text


def test_a_top_level_fence_after_a_blank_line_ends_the_list():
    text = "- a\n  - b\n\n```bash\nrun\n```"
    assert normalize(text) == "- a\n    - b\n\n```bash\nrun\n```"


# --- links -------------------------------------------------------------------

def test_markdown_links_become_site_pages_or_github():
    text = "[ch08](08_toppra.md) [nb](../notebooks/08_x.ipynb#sec) [demo](../demos/00_start_here.py) [top](#a)"
    out = prep._rewrite(text, "06_path_smoothing.md")
    assert "[ch08](08_toppra.md)" in out
    assert "[nb](notebooks/08_x.md#sec)" in out
    assert f"[demo]({prep.REPO_URL}/blob/master/demos/00_start_here.py)" in out
    assert "[top](#a)" in out


def test_raw_html_is_relative_to_the_source_file_like_markdown_links():
    # Zensical rewrites raw HTML URLs relative to the page's source file, as it does Markdown links (#66): a URL made
    # relative to the rendered page (08_toppra/) would gain one ../ too many and miss under /v1/.
    out = prep._rewrite('<img src="figures/x.png"> <a href="07_path_vs_trajectory.md">7</a>', "08_toppra.md")
    assert 'src="figures/x.png"' in out and 'href="07_path_vs_trajectory.md"' in out
    nested = prep._rewrite('<img src="../docs/figures/x.png">', "notebooks/01_demo.md")
    assert 'src="../figures/x.png"' in nested
    home = prep._rewrite('<img src="docs/assets/hero.gif">', "index.md")
    assert 'src="assets/hero.gif"' in home


def test_notebook_pages_link_back_to_chapters_and_to_their_own_plots():
    text = "[ch](../docs/08_toppra.md) ![p](08_x_files/08_x_3_0.png)"
    out = prep._rewrite(text, "notebooks/08_x.md")
    assert "[ch](../08_toppra.md)" in out and "![p](08_x_files/08_x_3_0.png)" in out


def test_alerts_and_details():
    out = prep.adapt("> [!TIP]\n> **Break it.** Do x.\n\n<details>\n<summary>Q</summary>\n\nA\n</details>", "05_x.md")
    assert out.startswith('!!! tip ""\n    **Break it.** Do x.')
    assert '<details markdown="1">' in out


# --- notebooks -----------------------------------------------------------------

def test_notebook_plots_become_files_with_their_titles_as_alt_text(tmp_path):
    nbformat = pytest.importorskip("nbformat")
    pytest.importorskip("nbconvert")
    png = "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNkYPhfDwAChwGA60e6kgAAAABJRU5ErkJggg=="
    nb = nbformat.v4.new_notebook(cells=[
        nbformat.v4.new_markdown_cell("# Title\n\nSee [ch01](../docs/01_configuration_space.md)."),
        nbformat.v4.new_code_cell('ax.set_title("C-space [rad]")\nplt.show()', outputs=[
            nbformat.v4.new_output("display_data", data={"image/png": png, "text/plain": "<Figure>"})]),
    ])
    path = tmp_path / "01_demo.ipynb"
    path.write_text(json.dumps(nb))
    out_dir = tmp_path / "out"
    markdown = prep.notebook_to_markdown(path, out_dir)
    assert "![Plot: C-space (rad)](01_demo_files/01_demo_1_0.png)" in markdown  # brackets would break the image
    assert (out_dir / "01_demo_files" / "01_demo_1_0.png").exists()
    assert markdown.startswith("---\nsearch:\n  exclude: true\n---\n")  # notebooks stay out of search
    # Download saves the notebook itself, served from the site next to its plots (not GitHub's HTML page for it).
    assert '[Download this notebook (.ipynb)](01_demo_files/01_demo.ipynb.json){ .md-button download="01_demo.ipynb" }' \
        in markdown
    assert (out_dir / "01_demo_files" / "01_demo.ipynb.json").read_bytes() == path.read_bytes()
    assert prep._rewrite("[x](01_demo_files/01_demo.ipynb.json)", "notebooks/01_demo.md") == \
        "[x](01_demo_files/01_demo.ipynb.json)"                                # the link survives site_prep's rewrite


def test_prepare_builds_a_complete_tree(tmp_path):
    pytest.importorskip("nbconvert")
    out = prep.prepare(tmp_path / "site-src")
    assert (out / "index.md").exists() and (out / "exercises.md").exists()
    assert sorted(p.name for p in (out / "notebooks").glob("*.md")) == \
        sorted(p.stem + ".md" for p in (prep.ROOT / "notebooks").glob("*.ipynb"))
    assert (out / prep.WIDGETS).exists()  # the real bundle or the empty stand-in module
    assert "> [!" not in (out / "08_toppra.md").read_text()


def test_preparation_keeps_watched_directory_and_unchanged_files(tmp_path):
    pytest.importorskip("nbconvert")
    out = prep.prepare(tmp_path / "site-src")
    directory_inode = out.stat().st_ino
    home_mtime = (out / "index.md").stat().st_mtime_ns
    (out / "removed.md").write_text("stale input")
    prep.prepare(out)
    assert out.stat().st_ino == directory_inode
    assert (out / "index.md").stat().st_mtime_ns == home_mtime
    assert not (out / "removed.md").exists()


# --- site_post ---------------------------------------------------------------

def test_every_image_after_the_first_is_lazy_and_widget_fallbacks_always_are():
    html = '<img src="a.png"><img src="b.png"><cspace-twin><img src="c.png"></cspace-twin>'
    out = post.lazy_images(html)
    assert out.startswith('<img src="a.png">')
    assert out.count('loading="lazy"') == 2


def test_lazy_png_reserves_its_aspect_ratio_without_overriding_author_sizes(tmp_path):
    import struct

    (tmp_path / "plot.png").write_bytes(b"\x89PNG\r\n\x1a\n" + b"\x00" * 8 + struct.pack(">II", 800, 600))
    out = post.image_dimensions('<img loading="lazy" src="plot.png" width="400">', tmp_path)
    assert 'width="400"' in out and 'height="300"' in out
    assert post.image_dimensions(out, tmp_path) == out
    out = post.image_dimensions('<img src="plot.png">', tmp_path)
    assert 'width="800"' in out and 'height="600"' in out
    for tag in ('<img src="missing.png">', '<img src="https://example.org/plot.png">',
                '<img src="plot.png" width="50%">', '<img src="plot.png" width="30" height="40">'):
        assert post.image_dimensions(tag, tmp_path) == tag


def test_math_assets_stay_for_equations_and_instant_navigation():
    assets = ('<link rel="stylesheet" href="../../assets/katex/katex.min.css">'
              '<script src="../../assets/katex/katex.min.js"></script>'
              '<script src="../../assets/katex/contrib/auto-render.min.js"></script>'
              '<script src="../../assets/javascripts/katex.js"></script>')
    ordinary = '<script src="assets/javascripts/hero.js"></script>'
    assert post.math_assets('<article>No equations</article>' + assets + ordinary) == (
        '<article>No equations</article>' + ordinary)
    for content in ('<article><span class="arithmatex">x</span></article>',
                    "<article><span class='arithmatex inline'>x</span></article>",
                    '<script type="application/json">{"features":["navigation.instant"]}</script>'):
        assert post.math_assets(content + assets) == content + assets


def test_an_unpinned_third_party_script_fails_the_build():
    with pytest.raises(SystemExit, match="no integrity hash"):
        post.pin_third_party('<script src="https://cdn.example.org/x.js"></script>', "page.html")
    canonical = '<link rel="canonical" href="https://example.org/">'
    assert post.pin_third_party(canonical, "page.html") == canonical  # loads nothing that runs


def test_pin_third_party_handles_self_closing_tags(monkeypatch):
    monkeypatch.setitem(post.THIRD_PARTY, "https://cdn.example.org/x.css", "sha384-abc")
    out = post.pin_third_party('<link rel="stylesheet" href="https://cdn.example.org/x.css" />', "page.html")
    assert out == '<link rel="stylesheet" href="https://cdn.example.org/x.css" integrity="sha384-abc" crossorigin="anonymous"/>'


# --- feedback links (docs-platform E5) --------------------------------------

def test_chapters_get_a_feedback_box_above_their_footer_and_other_pages_dont():
    page = "# 08 TOPP-RA\n\nText.\n\n---\n\n**Previous:** [07](07_x.md)"
    out = prep.add_feedback(page, "08_toppra.md")
    assert out.index('!!! question "Was this chapter clear?"') < out.index("**Previous:**")
    assert "issues/new?template=lesson.yml&where=docs%2F08_toppra.md" in out
    assert prep.add_feedback(page, "glossary.md") == page


def test_task_boxes_and_code_line_anchors_are_hidden_from_screen_readers():
    html = ('<li class="task-list-item"><label class="task-list-control"><input type="checkbox" disabled/>'
            '<input type="checkbox" disabled checked/>'
            '<span class="task-list-indicator"></span></label> Why C-space</li>'
            '<span id="__span-0-1"><a id="__codelineno-0-1" name="__codelineno-0-1" href="#__codelineno-0-1"></a>x = 1</span>')
    out = post.quiet_decorations(html)
    assert '<input type="checkbox" disabled aria-hidden="true">' in out
    assert '<input type="checkbox" disabled checked aria-hidden="true">' in out
    assert '<a id="__codelineno-0-1" name="__codelineno-0-1" href="#__codelineno-0-1" aria-hidden="true" tabindex="-1"></a>' in out
    assert post.quiet_decorations(out) == out  # idempotent: running the step twice changes nothing


def test_headings_read_cleanly_in_a_screen_readers_headings_list():
    """#160: no "¶" at the end of every heading's name, maths kept in it, no TeX in landmark labels."""
    math = ('<math xmlns="http://www.w3.org/1998/Math/MathML"><semantics><mrow><mi>S</mi><mi>E</mi><mo>(</mo><mn>3</mn>'
            '<mo>)</mo></mrow><annotation encoding="application/x-tex">SE(3)</annotation></semantics></math>')
    html = (f'<nav class="md-nav" aria-label="2. Homogeneous Transforms (\\(SE(3)\\))"></nav>'
            f'<h2 id="t">2. Homogeneous Transforms (<span class="katex-mathml">{math}</span>)'
            '<a class="headerlink" href="#t" title="Permanent link">&para;</a></h2>'
            f'<a class="md-nav__link" href="#t">2. Homogeneous Transforms ({math})</a><p>Body {math}</p>')
    out = post.quiet_decorations(html)
    assert '<nav class="md-nav" aria-label="2. Homogeneous Transforms (SE(3))">' in out
    assert '<a class="headerlink" href="#t" title="Permanent link" aria-hidden="true" tabindex="-1">&para;</a>' in out
    heading, body = out.split("<p>")
    assert heading.count('<math xmlns="http://www.w3.org/1998/Math/MathML" aria-label="SE(3)">') == 2   # h2 and link
    assert "aria-label" not in body          # a formula in the text is read as MathML, as before
    assert post.quiet_decorations(out) == out


def test_the_version_menu_shows_keyboard_focus():
    """#160: the theme removes the outline on the version menu's button and links."""
    css = (TOOLS.parent / "docs" / "assets" / "stylesheets" / "a11y.css").read_text()
    rule = re.search(r"\.md-version__current:focus-visible[^{]*\{([^}]*)\}", css)
    assert rule and ".md-version__link:focus-visible" in rule.group(0) and "outline: 2px solid" in rule.group(1)


def test_other_checkboxes_and_links_are_left_alone():
    html = '<input type="checkbox" id="__toc"><a id="top" href="#top">Top</a><a href="#__codelineno-0-1">line 1</a>'
    assert post.quiet_decorations(html) == html


EDIT = "https://github.com/autonomics-labs/arm-planning-is-not-magic/edit/master/"


def _edit_button(src):
    return (f'<a href="{EDIT}docs/{src}" title="Edit this page" class="md-content__button md-icon" rel="edit">'
            '<svg viewBox="0 0 24 24"><path d="M0 0"/></svg></a>')


@pytest.mark.parametrize("page_src,expected", [
    ("index.md", f'href="{EDIT}README.md"'),                      # the home page is the README
    ("exercises.md", f'href="{EDIT}exercises/README.md"'),
    ("01_configuration_space.md", f'href="{EDIT}docs/01_configuration_space.md"'),   # a real docs/ file: unchanged
])
def test_edit_this_page_opens_the_file_the_page_is_made_from(page_src, expected):
    out = post.edit_links("<article>" + _edit_button(page_src) + "</article>")
    assert expected in out and 'rel="edit"' in out
    assert post.edit_links(out) == out


def test_a_notebook_page_has_no_edit_button():
    out = post.edit_links("<article>" + _edit_button("notebooks/01_configuration_space.md") + "<p>x</p></article>")
    assert out == "<article><p>x</p></article>"


# --- badges: local SVGs on the site, so no page asks another server for anything (docs/privacy.md) -----------
@pytest.mark.parametrize("url, name, label, message", [
    ("https://colab.research.google.com/assets/colab-badge.svg", "colab.svg", "Open in", "Colab"),
    ("https://img.shields.io/github/v/release/autonomics-labs/arm-planning-is-not-magic", "release.svg", "release", "v1.3.0"),
    ("https://github.com/autonomics-labs/arm-planning-is-not-magic/actions/workflows/ci.yml/badge.svg?branch=master",
     "ci.svg", "CI", "GitHub Actions"),
    ("https://zenodo.org/badge/DOI/10.5281/zenodo.25690391.svg", "doi.svg", "DOI", "10.5281/zenodo.25690391"),
    ("https://img.shields.io/badge/license-MIT-green", "license-mit.svg", "license", "MIT"),
    ("https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12%20%7C%203.13-blue",
     "python-3-10-3-11-3-12-3-13.svg", "python", "3.10 | 3.11 | 3.12 | 3.13"),
    ("https://img.shields.io/badge/run_in_your_browser-beta-F37726?logo=jupyter&logoColor=white",
     "run-in-your-browser-beta.svg", "run in your browser", "beta"),
    ("https://img.shields.io/badge/a--b__c-d-red", "a-b-c-d.svg", "a-b_c", "d"),            # shields' escapes
])
def test_each_remote_badge_has_a_local_copy(url, name, label, message):
    assert prep.badge_for(url, "1.3.0")[:3] == (name, label, message)


def test_badges_are_rewritten_relative_to_each_page_and_written_once():
    badges = {}
    page = "[![Open in Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/x)"
    assert prep.localize_badges(page, "index.md", "1.3.0", badges) == \
        "[![Open in Colab](assets/badges/colab.svg)](https://colab.research.google.com/x)"   # the link stays
    nested = prep.localize_badges(page, "notebooks/01_configuration_space.md", "1.3.0", badges)
    assert "](../assets/badges/colab.svg)" in nested
    html = '<img src="https://img.shields.io/badge/license-MIT-green" alt="License">'
    assert prep.localize_badges(html, "index.md", "1.3.0", badges) == '<img src="assets/badges/license-mit.svg" alt="License">'
    assert sorted(badges) == ["colab.svg", "license-mit.svg"]


def test_an_off_site_image_that_isnt_a_known_badge_fails_the_build():
    with pytest.raises(ValueError, match="off-site image https://example.com/pic.png"):
        prep.localize_badges("![pic](https://example.com/pic.png)", "index.md", "1.3.0", {})
    with pytest.raises(ValueError, match="off-site image"):
        prep.localize_badges("![dynamic](https://img.shields.io/github/stars/x/y)", "index.md", "1.3.0", {})


def test_a_badge_svg_is_valid_named_and_readable():
    import xml.etree.ElementTree as ET
    svg = prep.badge_svg("run in your browser", "beta", "F37726")
    root = ET.fromstring(svg)
    assert root.get("role") == "img" and root.get("aria-label") == "run in your browser: beta"
    texts = root.findall(".//{http://www.w3.org/2000/svg}text")
    assert [t.text for t in texts] == ["run in your browser", "beta"]
    assert texts[1].get("fill") == "#1b1f23"          # dark on orange reads better than white (WCAG contrast)
    assert prep.badge_svg("x", "y", "blue") == prep.badge_svg("x", "y", "#007ec6")   # names are shields' colours


def test_the_release_badge_shows_the_version_being_built(tmp_path):
    (tmp_path / "pyproject.toml").write_text('[project]\nname = "x"\nversion = "1.4.0"\n', encoding="utf-8")
    assert prep._version(tmp_path) == "1.4.0"


def test_prepared_pages_reference_no_off_site_image(tmp_path):
    pytest.importorskip("nbconvert")
    import re
    out = prep.prepare(tmp_path / "site-src")
    for page in out.rglob("*.md"):
        if page.relative_to(out).as_posix().startswith("assets/"):
            continue
        assert not re.search(r"!\[[^\]]*\]\(https?://|<img\b[^>]*\bsrc=\"https?://", page.read_text()), page
    assert (out / prep.BADGE_DIR / "release.svg").exists()


@pytest.mark.parametrize("page", [
    '![CI](https://img.shields.io/badge/a-b-blue "CI status")',                  # a title after the URL
    "![a [b] c](https://img.shields.io/badge/a-b-blue)",                           # brackets in the alt text
    "![lic][l]\n\n[l]: https://img.shields.io/badge/a-b-blue",                     # a reference-style image
    "![l]\n\n[l]: https://img.shields.io/badge/a-b-blue",                          # a shortcut reference
    "<img src='https://img.shields.io/badge/a-b-blue' alt='x'>",                   # single quotes
    "<img alt=x src=https://img.shields.io/badge/a-b-blue>",                       # no quotes
])
def test_every_way_of_writing_a_badge_image_gets_the_local_copy(page):
    out = prep.localize_badges(page, "index.md", "1.3.0", {})
    assert "https://img.shields.io" not in out and "assets/badges/a-b.svg" in out


def test_an_off_site_srcset_fails_and_links_stay_links():
    with pytest.raises(ValueError, match=r"off-site image https://example\.com/a\.png: "):
        prep.localize_badges('<picture><source srcset="https://example.com/a.png 1x"><img src="x.png" alt="x">'
                             "</picture>", "index.md", "1.3.0", {})
    for page in ("[docs][d]\n\n[d]: https://docs.example.com/page", "[a](https://example.com/x.png)",
                 "Write `src=\"https://example.com\"` in prose."):
        assert prep.localize_badges(page, "index.md", "1.3.0", {}) == page


@pytest.mark.parametrize("page", [
    '<img src="local.png" srcset="https://example.com/a.png 2x">',                # after a local src
    '<img alt="x" src="a.png" srcset="b.png 2x, https://example.com/a.png 3x">',  # later in a srcset
    "<img src=https://example.com/a.png alt=x>",                                    # no quotes
    '<IMG ALT="x"\n     SRC="https://example.com/a.png">',                          # upper case, over two lines
])
def test_an_off_site_image_anywhere_in_the_tag_fails(page):
    with pytest.raises(ValueError, match=r"off-site image https://example\.com/a\.png: "):
        prep.localize_badges(page, "index.md", "1.3.0", {})


def test_a_formula_that_becomes_too_wide_after_load_is_reachable_by_keyboard(tmp_path):
    """KaTeX renders formulas, and their fonts arrive, after a11y.js first measures the page: a display formula that
    only overflows then must still get its tabindex (WCAG 2.1.1). The site's axe gate caught this once, by chance."""
    pytest.importorskip("playwright")
    from playwright.sync_api import Error, sync_playwright

    tools = Path(__file__).resolve().parents[1] / "tools"
    import sys
    sys.path.insert(0, str(tools))
    from static_server import serve

    root = Path(__file__).resolve().parents[1]
    (tmp_path / "a11y.js").write_text((root / "docs" / "assets" / "javascripts" / "a11y.js").read_text(encoding="utf-8"),
                                      encoding="utf-8")
    (tmp_path / "index.html").write_text(
        "<!doctype html><html lang='en'><head><title>t</title><style>article{width:300px}"
        ".katex-display{display:block;overflow-x:auto}</style></head><body><article class='md-typeset'><p>text</p>"
        "</article><script src='a11y.js'></script></body></html>", encoding="utf-8")
    server, base = serve(tmp_path)
    try:
        with sync_playwright() as pw:
            try:
                browser = pw.chromium.launch()
            except Error as error:
                pytest.skip(f"no headless Chromium: {error}")
            page = browser.new_page()
            page.goto(base, wait_until="load")
            page.wait_for_timeout(100)                       # a11y.js has measured: nothing overflows yet
            page.evaluate("""() => { const a = document.createElement('div'); a.className = 'arithmatex';
                a.innerHTML = '<span class="katex-display"><span style="display:inline-block;width:900px">x</span></span>';
                document.querySelector('article').appendChild(a); }""")
            page.wait_for_timeout(300)
            assert page.evaluate("document.querySelector('.katex-display').getAttribute('tabindex')") == "0"
            browser.close()
    finally:
        server.shutdown()


# --- maths rendered at build time (persona pre-flight F4: the text no longer reflows under a reader) --------------
def _node():
    import shutil
    node = shutil.which("node")
    if node is None:
        pytest.skip("needs Node (the site build has it)")
    return node


def test_maths_is_rendered_at_build_time_like_the_browser_did(tmp_path):
    import subprocess
    node = _node()
    page = tmp_path / "index.html"
    page.write_text('<p>Inline <span class="arithmatex">\\(\\theta_1 &lt; \\pi\\)</span> and</p>'
                    '<div class="arithmatex">\\[J = \\begin{bmatrix} a \\\\ b \\end{bmatrix}\\]</div>', encoding="utf-8")
    script = TOOLS / "prerender_math.mjs"
    run = subprocess.run([node, str(script), str(tmp_path)], capture_output=True, text=True)
    assert run.returncode == 0 and "2 formula(s), 0 error(s)" in run.stdout, run.stderr
    html = page.read_text(encoding="utf-8")
    assert html.count('class="katex"') == 2 and html.count('class="katex-display"') == 1   # inline + display
    assert "\\(" not in html and "\\[" not in html and "<math" in html                     # MathML for screen readers
    # A page translator leaves every formula alone (#146): Google's turned a subscript i into 私.
    assert html.count('class="arithmatex" translate="no"') == html.count('class="arithmatex"') == 2
    page.write_text('<span class="arithmatex">\\(\\frac{1}{\\)</span>', encoding="utf-8")   # broken TeX
    run = subprocess.run([node, str(script), str(tmp_path)], capture_output=True, text=True)
    assert run.returncode == 1 and "1 error(s)" in run.stdout


def test_maths_is_rendered_when_the_script_is_reached_through_a_symlink(tmp_path):
    """macOS's /tmp is a link to /private/tmp, and Node names the script by its real path: the run used to see a
    different path from the one it was given, skip everything and exit 0, leaving a release build with raw TeX."""
    import subprocess
    node = _node()
    (tmp_path / "site").mkdir()
    page = tmp_path / "site" / "index.html"
    page.write_text('<span class="arithmatex">\\(x^2\\)</span>', encoding="utf-8")
    (tmp_path / "tools").symlink_to(TOOLS, target_is_directory=True)
    linked = tmp_path / "tools" / "prerender_math.mjs"
    run = subprocess.run([node, str(linked), str(tmp_path / "site")], capture_output=True, text=True)
    assert run.returncode == 0 and "1 formula(s), 0 error(s)" in run.stdout, (run.stdout, run.stderr)
    assert 'class="katex"' in page.read_text(encoding="utf-8")


def test_site_post_fails_when_the_maths_step_reports_nothing(tmp_path, monkeypatch):
    """Silence from prerender_math means it didn't run: dropping KaTeX's JavaScript then would leave raw TeX."""
    import subprocess
    _node()
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: subprocess.CompletedProcess(a, 0, stdout="", stderr=""))
    with pytest.raises(SystemExit, match="without rendering anything"):
        post.prerender_math(tmp_path)


def test_prerendered_pages_drop_katex_scripts_but_keep_its_stylesheet():
    page = ('<head><link rel="stylesheet" href="../assets/katex/katex.min.css"></head><body>'
            '<span class="arithmatex"><span class="katex">x</span></span>'
            '<script src="../assets/javascripts/katex.js"></script><script src="../assets/katex/katex.min.js"></script>'
            '<script src="../assets/katex/contrib/auto-render.min.js"></script><script src="../assets/javascripts/a11y.js">'
            "</script></body>")
    done = post.math_assets(page, prerendered=True)
    assert "katex.min.css" in done and "a11y.js" in done
    assert "katex.js" not in done and "katex.min.js" not in done and "auto-render" not in done
    assert post.math_assets(page) == page                     # not prerendered (no Node): the browser renders it


def test_widget_heights_writes_the_table_the_loader_reads(tmp_path, monkeypatch):
    heights = _load("widget_heights")
    text = heights.render({"cspace-twin chapter01": [1715, 1673, 1587, 968, 892, 856, 969]})
    assert "export const WIDTHS = [320, 375, 412, 600, 768, 1024, 1280];" in text
    assert '"cspace-twin chapter01": [1715, 1673, 1587, 968, 892, 856, 969],' in text
    table = (Path(__file__).resolve().parents[1] / "web" / "src" / "widget-heights.ts").read_text(encoding="utf-8")
    assert table.startswith("// Generated by tools/widget_heights.py")


def test_math_assets_finds_katex_tags_however_they_are_written():
    """An HTML parser, not a regular expression, finds the tags (CodeQL py/bad-tag-filter): upper case, single quotes,
    a line break inside the tag, whitespace in the end tag, a self-closing link. Everything else on the page, a tag
    inside a comment included, stays byte for byte."""
    keep = ('<p>Prose with <code>&lt;script&gt;</code> in it.</p>'
            '<!-- <script src="../assets/katex/katex.min.js"></script> -->'
            '<script>const s = "<\\/script>";</script><SCRIPT src="../assets/javascripts/a11y.js"></SCRIPT>')
    page = ('<HEAD><LINK REL="stylesheet" HREF="../assets/katex/katex.min.css"/></HEAD><body>' + keep +
            "<SCRIPT SRC='../assets/katex/katex.min.js'></SCRIPT >"
            '<script\n  src="../assets/katex/contrib/auto-render.min.js"\n></script\n>'
            '<script src="../assets/javascripts/katex.js" defer></script></body>')
    assert post.math_assets(page) == '<HEAD></HEAD><body>' + keep + "</body>"     # no maths on the page: all of KaTeX
    with_maths = page.replace("<body>", '<body><span class="arithmatex"><span class="katex">x</span></span>')
    done = post.math_assets(with_maths, prerendered=True)                        # rendered at build time: its CSS only
    assert "katex.min.css" in done and "katex.min.js'" not in done and "auto-render" not in done
    assert "javascripts/katex.js" not in done and keep in done


def test_every_main_chapter_embeds_a_widget():
    """The README ("Three ways in") and the teaching guide promise a widget in every chapter from 01 to 10. The
    widgets are the ones in the one list, web/src/widgets.json."""
    import json
    root = TOOLS.parent
    tags = list(json.loads((root / "web" / "src" / "widgets.json").read_text(encoding="utf-8")))
    assert len(tags) >= 10
    for chapter in range(1, 11):
        page = next((root / "docs").glob(f"{chapter:02d}_*.md"))
        assert any(f"<{tag}" in page.read_text(encoding="utf-8") for tag in tags), f"{page.name} has no widget"
