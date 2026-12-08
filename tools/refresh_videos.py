"""Refresh tools/videos.json, the course's copy of the videos site's list of videos.

    python tools/refresh_videos.py           # download the live list over the copy, then write the chapters' links
    python tools/refresh_videos.py --links   # only write the chapters' links, from the copy (no network)
    python tools/refresh_videos.py --check   # exit 1 if the copy differs from the live list (CI, weekly)

Each chapter's "Watch the video" line is written into its Markdown from the copy (tools/site_prep.py's
write_video_links), so GitHub and the site show the same link, and a build never needs the network. The videos site
publishes the list at URL, byte for byte as its repo has it. --check uses the standard library only.
"""
import importlib.util
import json
import sys
import urllib.request
from pathlib import Path

URL = "https://autonomics-labs.github.io/arm-planning-videos/videos.json"
COPY = Path(__file__).with_name("videos.json")


def fetch(url: str = URL) -> bytes:
    with urllib.request.urlopen(url, timeout=30) as response:
        live = response.read()
    if not isinstance(json.loads(live), list):
        raise ValueError(f"{url} is not a list of videos")
    return live


def write_links() -> list:
    """The chapters' "Watch the video" lines, from the copy: site_prep's write_video_links, loaded only here."""
    spec = importlib.util.spec_from_file_location("site_prep", Path(__file__).with_name("site_prep.py"))
    site_prep = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(site_prep)
    changed = site_prep.write_video_links(COPY.parents[1])
    print(f"Updated the video link on {', '.join(changed)}" if changed else "Every chapter's video link is current")
    return changed


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv not in ([], ["--check"], ["--links"]):
        print(__doc__)
        return 2
    if argv == ["--links"]:
        write_links()
        return 0
    live = fetch()
    if argv == ["--check"]:
        if COPY.read_bytes() != live:
            print(f"::error::{COPY.name} is out of date with {URL}: run python tools/refresh_videos.py and commit it")
            return 1
        print(f"{COPY.name} matches {URL}")
        return 0
    COPY.write_bytes(live)
    print(f"Wrote {COPY.name} from {URL} ({len(json.loads(live))} videos)")
    write_links()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
