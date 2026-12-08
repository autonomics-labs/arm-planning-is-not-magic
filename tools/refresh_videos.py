"""Refresh tools/videos.json, the course's copy of the videos site's list of videos.

    python tools/refresh_videos.py           # download the live list over the copy
    python tools/refresh_videos.py --check   # exit 1 if the copy differs from the live list (CI, weekly)

The site build links each chapter to its video from the copy (tools/site_prep.py), so a build never needs the
network and gives the same pages every time. The videos site publishes the list at URL, byte for byte as its repo
has it. Standard library only.
"""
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


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv not in ([], ["--check"]):
        print(__doc__)
        return 2
    live = fetch()
    if argv == ["--check"]:
        if COPY.read_bytes() != live:
            print(f"::error::{COPY.name} is out of date with {URL}: run python tools/refresh_videos.py and commit it")
            return 1
        print(f"{COPY.name} matches {URL}")
        return 0
    COPY.write_bytes(live)
    print(f"Wrote {COPY.name} from {URL} ({len(json.loads(live))} videos)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
