#!/usr/bin/env python3
"""Post-merge release step, run by .github/workflows/post-merge.yml.

Reads the version bump checked in the merged PR's body (or MANUAL_BUMP), bumps
pyproject.toml, prepends the PR's ```changelog block to CHANGELOG.md, and writes
`version=<new>` to $GITHUB_OUTPUT plus release notes to $RUNNER_TEMP/release-notes.md.
Writes no output (so later steps skip) when there is nothing to release.
The helpers are unit-tested in tests/test_post_merge.py.
"""

import datetime
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

_CHECKED_BUMP = re.compile(r"^\s*-\s*\[[xX]\]\s*`(patch|minor|major)`", re.MULTILINE)
_CHANGELOG_BLOCK = re.compile(r"```changelog[ \t]*\n(.*?)```", re.DOTALL)
_VERSION = re.compile(r'^version\s*=\s*"([^"]+)"', re.MULTILINE)


def parse_bump(body):
    """Return the single checked bump type in a PR body, or None if none is checked."""
    found = _CHECKED_BUMP.findall(body or "")
    if len(found) > 1:
        raise ValueError(f"more than one version bump is checked: {found}")
    return found[0] if found else None


def semver_bump(version, bump):
    major, minor, patch = map(int, version.split("."))
    if bump == "major":
        return f"{major + 1}.0.0"
    if bump == "minor":
        return f"{major}.{minor + 1}.0"
    return f"{major}.{minor}.{patch + 1}"


def bump_pyproject(text, bump):
    """Bump the first top-level `version = "..."` line; return (new_text, new_version)."""
    m = _VERSION.search(text)
    if not m:
        raise ValueError("no version field in pyproject.toml")
    new_version = semver_bump(m.group(1), bump)
    return text[: m.start(1)] + new_version + text[m.end(1):], new_version


def changelog_entries(body):
    """Return the PR's changelog block without empty bullets, or None if it is empty."""
    m = _CHANGELOG_BLOCK.search(body or "")
    if not m:
        return None
    lines = [line for line in m.group(1).splitlines() if line.strip() not in ("-", "*")]
    return "\n".join(lines).strip() or None


def insert_changelog(changelog, version, date, entries):
    """Insert a release section above the latest release (below `## [Unreleased]`)."""
    m = re.search(r"^## \[(?!Unreleased\])", changelog, re.MULTILINE)
    at = m.start() if m else len(changelog)
    return f"{changelog[:at]}## [{version}] - {date}\n\n{entries}\n\n\n{changelog[at:]}"


def find_merged_pr(repo, sha):
    # The commit→PR association can lag a few seconds behind the merge.
    for _ in range(5):
        out = subprocess.run(
            ["gh", "api", f"repos/{repo}/commits/{sha}/pulls"],
            capture_output=True, text=True, check=True,
        ).stdout
        prs = [pr for pr in json.loads(out or "[]") if pr.get("merged_at")]
        if prs:
            return prs[0]
        time.sleep(3)
    return None


def main():
    body = ""
    bump = os.environ.get("MANUAL_BUMP", "").strip()
    if bump:
        print(f"Manual dispatch: {bump} bump")
    else:
        sha = os.environ["HEAD_SHA"]
        pr = find_merged_pr(os.environ["GITHUB_REPOSITORY"], sha)
        if not pr:
            print(f"No merged PR found for {sha[:8]}; skipping.")
            return
        body = pr.get("body") or ""
        bump = parse_bump(body)
        if not bump:
            print(f"PR #{pr['number']} has no version bump checked; skipping.")
            return
        print(f"PR #{pr['number']} requests a {bump} bump")

    pyproject = Path("pyproject.toml")
    text, version = bump_pyproject(pyproject.read_text(), bump)
    pyproject.write_text(text)

    entries = changelog_entries(body)
    if entries:
        changelog = Path("CHANGELOG.md")
        today = datetime.date.today().isoformat()
        changelog.write_text(insert_changelog(changelog.read_text(), version, today, entries))

    notes = entries or "See [CHANGELOG.md](CHANGELOG.md)."
    Path(os.environ["RUNNER_TEMP"], "release-notes.md").write_text(notes + "\n")
    with open(os.environ["GITHUB_OUTPUT"], "a") as f:
        f.write(f"version={version}\n")
    print(f"Bumped to {version}")


if __name__ == "__main__":
    try:
        main()
    except ValueError as e:
        print(f"::error::{e}")
        sys.exit(1)
