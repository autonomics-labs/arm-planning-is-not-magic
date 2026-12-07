"""Keep GitHub's repository traffic numbers longer than the 14 days GitHub keeps them (aggregate counts only).

    GH_TOKEN=<token with Administration: read> python tools/traffic_archive.py ARCHIVE_DIR

Fetches views, clones, popular paths and referrers for the github.com repository (not the docs site: GitHub Pages
has no analytics, and the site has none of its own, see docs/privacy.md), and merges them into ARCHIVE_DIR:
- views.json and clones.json: one row per UTC day ({count, uniques}), newest value wins for a day already stored;
- paths.json and referrers.json: one 14-day snapshot per run date.
Run weekly by .github/workflows/traffic.yml, which commits ARCHIVE_DIR to the `traffic-data` branch.
"""

import datetime
import json
import os
import subprocess
import sys
from pathlib import Path

REPO = os.environ.get("GITHUB_REPOSITORY", "autonomics-labs/arm-planning-is-not-magic")


def _api(path: str):
    out = subprocess.run(["gh", "api", f"repos/{REPO}/traffic/{path}"], stdout=subprocess.PIPE, text=True, check=True)
    return json.loads(out.stdout)


def merge_daily(archive: dict, fetched: list) -> dict:
    """Daily rows keyed by date (YYYY-MM-DD). GitHub's last day is still partial, so a later fetch overwrites it."""
    merged = dict(archive)
    for row in fetched:
        merged[row["timestamp"][:10]] = {"count": row["count"], "uniques": row["uniques"]}
    return dict(sorted(merged.items()))


def merge_snapshot(archive: dict, fetched: list, day: str) -> dict:
    """One 14-day snapshot keyed by date (YYYY-MM-DD)."""
    merged = dict(archive)
    merged[day] = fetched
    return dict(sorted(merged.items()))


def update(archive_dir: Path, fetch=_api, today=None) -> dict:
    """Merge one fetch into the archive files; return what was written (file name -> rows)."""
    today = today or datetime.datetime.now(datetime.timezone.utc).date().isoformat()
    archive_dir.mkdir(parents=True, exist_ok=True)

    def load(name):
        path = archive_dir / name
        return json.loads(path.read_text()) if path.exists() else {}

    written = {
        "views.json": merge_daily(load("views.json"), fetch("views")["views"]),
        "clones.json": merge_daily(load("clones.json"), fetch("clones")["clones"]),
        "paths.json": merge_snapshot(load("paths.json"), fetch("popular/paths"), today),
        "referrers.json": merge_snapshot(load("referrers.json"), fetch("popular/referrers"), today),
    }
    for name, rows in written.items():
        (archive_dir / name).write_text(json.dumps(rows, indent=1) + "\n")
    return written


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(__doc__)
        return 2
    written = update(Path(argv[0]))
    views = written["views.json"]
    print(f"traffic archive: {len(views)} days of views, {len(written['clones.json'])} days of clones "
          f"(latest {max(views) if views else '-'})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
