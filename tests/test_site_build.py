"""The docs-site build steps (tools/site_prep.py before the engine, tools/site_post.py after it).

site_prep turns the GitHub-first repo into plain Markdown any engine can build: links re-pointed, GitHub-style lists
and alerts translated, notebooks converted with their plots. site_post finishes the HTML.
"""

import importlib.util
import json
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
    assert markdown.startswith("---\nsearch:\n  exclude: true\n---\n")  # notebook text must not displace its chapter in search
    assert "[Download this notebook](" in markdown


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
