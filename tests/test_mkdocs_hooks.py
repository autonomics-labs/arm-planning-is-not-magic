"""The docs-site hook's list normalizer (tools/mkdocs_hooks.py): GitHub-style lists become lists Python-Markdown reads.

The docs are written for GitHub, which accepts 2-space nesting and a list right after a paragraph line. Python-Markdown
wants 4-space nesting and a blank line, or the site shows run-on paragraphs. The hook fixes that on the site only.
"""

import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("mkdocs")  # the hook imports mkdocs; it is in the `site` extra

_spec = importlib.util.spec_from_file_location("mkdocs_hooks", Path(__file__).resolve().parents[1] / "tools" / "mkdocs_hooks.py")
hooks = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(hooks)
normalize = hooks._normalize_lists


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
