"""The "For instructors" page (docs/teaching_guide.md, the teaching guide's old address).

The guide itself moved to the private instructors' repository. This page says what it holds and links to the access
form, a Google Form. The test fails on a placeholder (the page shipped with FORM_URL until the form existed) or on
an address that isn't Google Forms, so the page can't point nowhere.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / "docs" / "teaching_guide.md"


def test_the_request_access_link_is_the_real_form():
    page = PAGE.read_text(encoding="utf-8")
    link = re.search(r"\[Request access\]\(([^)]+)\)", page)
    assert link, "the page has no 'Request access' link"
    assert "FORM_URL" not in page, "replace the FORM_URL placeholder with the access form's address"
    assert re.fullmatch(r"https://(forms\.gle/\w+|docs\.google\.com/forms/d/e/[\w-]+/viewform(\?\S*)?)", link.group(1)), (
        f"not a Google Forms address: {link.group(1)}")


def test_the_page_keeps_the_guides_address_and_not_its_content():
    """Old links (the wiki, released PDFs, bookmarks) land here; the guide's sections live in the private repo."""
    nav = (ROOT / "mkdocs.yml").read_text(encoding="utf-8")
    assert "  - For instructors: teaching_guide.md\n" in nav
    page = PAGE.read_text(encoding="utf-8")
    assert page.startswith("# For instructors\n")
    for section in ("## A 4-week module", "## A 10-week class", "## Suggested graded assignments", "## Lab setup"):
        assert section not in page
    assert "../instructor/README.md" in page and "../exercises/solutions" in page   # the kit and solutions stay public
