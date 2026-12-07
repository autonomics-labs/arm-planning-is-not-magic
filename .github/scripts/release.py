#!/usr/bin/env python3
"""Release helper. The version bump travels inside the pull request, so CI never
has to push to master (which branch protection forbids).

    python .github/scripts/release.py bump minor   # you, in your PR: bump version + CHANGELOG
    python .github/scripts/release.py check        # CI (release-check.yml): PR box matches files
    python .github/scripts/release.py version      # CI (post-merge.yml): version to release
    python .github/scripts/release.py notes 0.7.0  # CI (post-merge.yml): release notes

Pure helpers are unit-tested in tests/test_release.py.
"""

import datetime
import os
import re
import subprocess
import sys
from pathlib import Path

_CHECKED_BOX = re.compile(r"^\s*-\s*\[[xX]\]\s*`(none|patch|minor|major)`", re.MULTILINE)
_VERSION = re.compile(r'^version\s*=\s*"([^"]+)"', re.MULTILINE)
_SECTION = re.compile(r"^## \[([^\]]+)\][^\n]*\n(.*?)(?=^## \[|\Z)", re.MULTILINE | re.DOTALL)


def parse_bump(body):
    """Return the bump checked in a PR body: 'patch', 'minor', 'major', or None (no release)."""
    found = _CHECKED_BOX.findall(body or "")
    if len(found) > 1:
        raise ValueError(f"more than one release box is checked: {found}")
    return None if not found or found[0] == "none" else found[0]


def semver_bump(version, bump):
    major, minor, patch = map(int, version.split("."))
    if bump == "major":
        return f"{major + 1}.0.0"
    if bump == "minor":
        return f"{major}.{minor + 1}.0"
    return f"{major}.{minor}.{patch + 1}"


def read_version(pyproject_text):
    m = _VERSION.search(pyproject_text)
    if not m:
        raise ValueError("no version field in pyproject.toml")
    return m.group(1)


def set_version(pyproject_text, version):
    """Replace the first top-level `version = "..."` (the [project] one)."""
    m = _VERSION.search(pyproject_text)
    if not m:
        raise ValueError("no version field in pyproject.toml")
    return pyproject_text[:m.start(1)] + version + pyproject_text[m.end(1):]


def changelog_section(changelog, name):
    """Entries under `## [name]`, or None if the section is missing or empty."""
    for title, body in _SECTION.findall(changelog):
        if title == name:
            return body.strip() or None
    return None


def release_changelog(changelog, version, date):
    """Turn the [Unreleased] entries into a `## [version] - date` section below it."""
    entries = changelog_section(changelog, "Unreleased")
    if entries is None:
        raise ValueError("CHANGELOG.md has no entries under ## [Unreleased] to release")
    m = re.search(r"^## \[Unreleased\][^\n]*\n.*?(?=^## \[|\Z)", changelog, re.MULTILINE | re.DOTALL)
    released = f"## [Unreleased]\n\n\n## [{version}] - {date}\n\n{entries}\n\n\n"
    return changelog[:m.start()] + released + changelog[m.end():]


def check(body, base_pyproject, head_pyproject, head_changelog):
    """Problems with a PR's release, as messages (empty list = consistent)."""
    bump = parse_bump(body)
    base, head = read_version(base_pyproject), read_version(head_pyproject)
    if bump is None:
        if head != base:
            return [f"pyproject.toml version changed {base} -> {head} but no version box "
                    "(patch/minor/major) is checked in the PR description"]
        return []
    problems = []
    expected = semver_bump(base, bump)
    if head != expected:
        problems.append(f"`{bump}` is checked, so pyproject.toml should be {expected} (it is {head}). "
                        f"Run: python .github/scripts/release.py bump {bump}")
    if changelog_section(head_changelog, expected) is None:
        problems.append(f"CHANGELOG.md needs a non-empty ## [{expected}] section. "
                        f"Run: python .github/scripts/release.py bump {bump}")
    return problems


def main(argv):
    command = argv[1] if len(argv) > 1 else ""
    pyproject, changelog = Path("pyproject.toml"), Path("CHANGELOG.md")

    if command == "bump" and len(argv) == 3 and argv[2] in ("patch", "minor", "major"):
        version = semver_bump(read_version(pyproject.read_text()), argv[2])
        today = datetime.datetime.now(datetime.timezone.utc).date().isoformat()  # UTC, like CI
        changelog.write_text(release_changelog(changelog.read_text(), version, today))
        pyproject.write_text(set_version(pyproject.read_text(), version))
        print(f"Bumped to {version}. Commit pyproject.toml and CHANGELOG.md, and tick `{argv[2]}` in the PR.")
    elif command == "check":
        base = subprocess.run(["git", "show", f"{os.environ['BASE_SHA']}:pyproject.toml"],
                              capture_output=True, text=True, check=True).stdout
        problems = check(os.environ.get("PR_BODY", ""), base, pyproject.read_text(), changelog.read_text())
        for problem in problems:
            print(f"::error::{problem}")
        if problems:
            return 1
        print("Release box, pyproject.toml and CHANGELOG.md agree.")
    elif command == "version":
        print(read_version(pyproject.read_text()))
    elif command == "notes" and len(argv) == 3:
        print(changelog_section(changelog.read_text(), argv[2]) or "See CHANGELOG.md.")
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except ValueError as e:
        print(f"::error::{e}")
        sys.exit(1)
