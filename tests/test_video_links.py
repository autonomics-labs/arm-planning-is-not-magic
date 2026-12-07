"""Every chapter with a recorded video links to it without embedding anything (zero third-party requests)."""

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
VIDEOS_URL = "https://autonomics-labs.github.io/arm-planning-videos/"
CHAPTER_VIDEOS = {
    "docs/00_setup.md": "00-start-here",
    "docs/01_configuration_space.md": "01-configuration-space",
    "docs/03_ik_vs_planning.md": "03-ik-vs-planning",
    "docs/04_collision_checking.md": "04-collision-checking",
    "docs/05_sampling_based_planning.md": "05-sampling-based-planning",
    "docs/06_path_smoothing.md": "06-path-smoothing",
    "docs/08_toppra.md": "08-toppra",
}


def test_readme_links_the_videos_site_with_no_embeds():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    assert VIDEOS_URL in readme
    assert "silent draft" not in readme                        # the videos are narrated (synthetic voice)
    assert not re.search(r"<(?:video|iframe|script)\b[^>]*arm-planning-videos", readme, re.I)


@pytest.mark.parametrize("doc_path,video_id", sorted(CHAPTER_VIDEOS.items()))
def test_video_chapters_have_watch_link_and_no_embeds(doc_path, video_id):
    text = (ROOT / doc_path).read_text(encoding="utf-8")
    assert f"[Watch the video]({VIDEOS_URL}#{video_id})" in text
    assert "silent draft" not in text
    assert not re.search(r"<(?:video|iframe|script|img)\b[^>]*arm-planning-videos", text, re.I)
