"""Every chapter with a video links to it, from one list, and nothing is embedded (zero third-party requests).

The list is the videos site's own videos.json. tools/videos.json is the course's copy, and each chapter's Markdown
carries the line `python tools/refresh_videos.py --links` writes from it, so GitHub and the site show the same link.
These tests fail if a line is missing, differs from the list, or appears where the list has no video. They read only
the copy, so they need no network; CI's weekly run checks the copy against the live list."""

import importlib.util
import json
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


prep = _load("site_prep")
refresh = _load("refresh_videos")
VIDEOS = json.loads((ROOT / prep.VIDEOS).read_text(encoding="utf-8"))
PAGES = sorted([*(ROOT / "docs").glob("*.md"), ROOT / "README.md", ROOT / "exercises" / "README.md"])


def test_every_video_in_the_list_has_one_chapter_page():
    pages = prep.video_pages(ROOT)
    assert len(pages) == len(VIDEOS) == len({video["id"] for video in VIDEOS})
    assert {"07_path_vs_trajectory.md", "09_ruckig_vs_toppra.md", "capstone.md"} <= set(pages)


@pytest.mark.parametrize("page,video", sorted(prep.video_pages(ROOT).items()),
                         ids=sorted(prep.video_pages(ROOT)))
def test_the_build_puts_one_watch_line_on_each_video_page(page, video):
    text = prep.link_video((ROOT / "docs" / page).read_text(encoding="utf-8"), page, video)
    line = prep.watch_line(video)
    assert text.count(line) == 1 and len(re.findall(r"\[Watch the [^\]]*\]\(", text)) == 1
    glance = text.index("\n## At a glance\n")
    assert glance < text.index(line) < text.index("\n---\n", glance)   # inside "At a glance", the top of the page


def test_the_length_is_the_lists_own_and_never_invented():
    video = {"id": "x", "title": "X", "duration_s": 27.7}
    assert prep.watch_line(video).startswith("[Watch the 28-second clip](")
    assert prep.watch_line({"id": "x", "title": "X", "duration_s": 19.7}).startswith("[Watch the 20-second clip](")
    assert prep.watch_line({"id": "x", "title": "X"}).startswith("[Watch the clip](")      # no length without duration_s


def test_a_page_with_nowhere_for_the_link_fails_the_build():
    video = {"id": "x", "title": "X"}
    glance = prep.link_video("# A\n\n## At a glance\n\n- one\n\n---\n\n## 1. B\n", "a.md", video)
    assert glance.index("- one") < glance.index("[Watch the") < glance.index("---")
    old = "# A\n\n## At a glance\n\n- one\n\n---\n\n## Run it\n\n[Watch the video](" + prep.VIDEOS_SITE + "#x): old.\n\ntext\n"
    moved = prep.link_video(old, "a.md", video)                  # an older page's line under "Run it" moves up
    assert moved.count("[Watch the") == 1 and moved.index("[Watch the") < moved.index("---")
    assert moved.endswith("## Run it\n\ntext\n") and prep.link_video(moved, "a.md", video) == moved
    with pytest.raises(ValueError, match="no '## At a glance'"):
        prep.link_video("# A\n\n## Run it\n\ntext\n", "a.md", video)


def test_a_tree_without_the_list_gets_no_links():                # releases before 1.4.1 keep their own lines
    assert prep.video_pages(ROOT / "no-such-tree") == {}


@pytest.mark.parametrize("page", PAGES, ids=lambda page: page.name)
def test_each_page_has_exactly_the_video_link_the_list_gives_it_and_embeds_none(page):
    text = page.read_text(encoding="utf-8")
    video = prep.video_pages(ROOT).get(page.name) if page.parent == ROOT / "docs" else None
    if video is None:
        assert "[Watch the" not in text, f"{page.name}: the list has no video for it"
    else:
        assert prep.link_video(text, page.name, video) == text, \
            f"{page.name}: its video link is missing or differs from {prep.VIDEOS}: run python tools/refresh_videos.py --links"
    assert "silent draft" not in text                            # the videos are narrated (synthetic voice)
    assert not re.search(r"<(?:video|iframe|script|img)\b[^>]*arm-planning-videos", text, re.I)


def test_readme_links_the_videos_site_without_listing_its_chapters():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    assert prep.VIDEOS_SITE in readme
    # A chapter list here went stale twice ("00, 01, 03–06 and 08 so far"): the videos site's list is the list.
    assert not re.search(r"videos[^\n]*chapters? \d\d", readme, re.I)


def test_refresh_writes_the_live_list_and_check_fails_only_when_the_copy_differs(tmp_path, monkeypatch, capsys):
    copy, live = tmp_path / "videos.json", (ROOT / prep.VIDEOS).read_bytes()
    monkeypatch.setattr(refresh, "COPY", copy)
    monkeypatch.setattr(refresh, "fetch", lambda url=refresh.URL: live)
    assert refresh.main([]) == 0 and copy.read_bytes() == live
    assert refresh.main(["--check"]) == 0
    copy.write_bytes(live.replace(b'"title"', b'"title" ', 1))
    assert refresh.main(["--check"]) == 1
    assert "out of date" in capsys.readouterr().out
    assert refresh.main(["--bad"]) == 2


def test_links_writes_each_line_once_and_then_changes_nothing(tmp_path, monkeypatch, capsys):
    for name in ("docs", "tools"):
        (tmp_path / name).mkdir()
    (tmp_path / prep.VIDEOS).write_bytes((ROOT / prep.VIDEOS).read_bytes())
    for page in prep.video_pages(ROOT):
        text = (ROOT / "docs" / page).read_text(encoding="utf-8")
        stale = re.sub(r"^\[Watch the .*\n\n", "", text, flags=re.M) if page < "05" else text.replace(
            "narrated, with captions.", "narrated.", 1)                       # half missing, half out of date
        (tmp_path / "docs" / page).write_text(stale, encoding="utf-8")
    monkeypatch.setattr(refresh, "COPY", tmp_path / prep.VIDEOS)
    assert refresh.main(["--links"]) == 0
    assert len(prep.write_video_links(tmp_path)) == 0                       # a second run changes nothing
    for page in prep.video_pages(ROOT):
        assert (tmp_path / "docs" / page).read_text(encoding="utf-8") == (ROOT / "docs" / page).read_text(encoding="utf-8")
