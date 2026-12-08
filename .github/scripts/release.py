#!/usr/bin/env python3
"""Release helper. The version bump travels inside the pull request, so CI never
has to push to master (which branch protection forbids).

    python .github/scripts/release.py bump minor   # you, in your PR: bump version + CHANGELOG + CITATION.cff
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
# CITATION.cff's top-level `version:` and `date-released:` lines (GitHub's "Cite this repository" shows them).
_CFF_FIELD = r'^{}:[ \t]*"?([^"\n]*?)"?[ \t]*$'
_NOTEBOOK_PIP = re.compile(r"(arm-planning-is-not-magic\.git)(?:@[0-9A-Za-z._-]+)?")
# The release the instructor kit's examples pin a class to (instructor/README.md): every vX.Y.Z there is one.
_RELEASE_TAG = re.compile(r"\bv\d+\.\d+\.\d+\b")
INSTRUCTOR_README = Path("instructor/README.md")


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


def read_citation(cff_text):
    """(version, date-released) from CITATION.cff; a missing field is None."""
    found = [re.search(_CFF_FIELD.format(name), cff_text, re.MULTILINE) for name in ("version", "date-released")]
    return tuple(m.group(1) if m else None for m in found)


def set_citation(cff_text, version, date):
    """Set CITATION.cff's version and date-released (quoted, so YAML keeps them strings)."""
    for name, value in (("version", version), ("date-released", date)):
        pattern = re.compile(_CFF_FIELD.format(name), re.MULTILINE)
        if not pattern.search(cff_text):
            raise ValueError(f"no {name} field in CITATION.cff")
        cff_text = pattern.sub(f'{name}: "{value}"', cff_text, count=1)
    return cff_text


def pin_notebook_installs(notebook_text, version):
    """Pin the Colab `%pip install ...git` line in a notebook to `@v<version>`."""
    return _NOTEBOOK_PIP.sub(rf"\1@v{version}", notebook_text)


def pin_release_examples(text, version):
    """Point every vX.Y.Z in the instructor kit's examples at the new release, so a class starts on the current one."""
    return _RELEASE_TAG.sub(f"v{version}", text)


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


def check(body, base_pyproject, head_pyproject, head_changelog, head_citation=None):
    """Problems with a PR's release, as messages (empty list = consistent).

    With CITATION.cff given, its version must equal pyproject.toml's on every PR, release or not, so the
    citation can't drift (it said 0.4.0 through the whole 0.5-1.0 series once).
    """
    bump = parse_bump(body)
    base, head = read_version(base_pyproject), read_version(head_pyproject)
    problems = []
    if head_citation is not None:
        cited, _ = read_citation(head_citation)
        if cited != head:
            problems.append(f"CITATION.cff says version {cited}, pyproject.toml says {head}. "
                            "`release.py bump` keeps them in step; to fix by hand, set CITATION.cff's "
                            f'version: "{head}"')
    if bump is None:
        if head != base:
            problems.append(f"pyproject.toml version changed {base} -> {head} but no version box "
                            "(patch/minor/major) is checked in the PR description")
        return problems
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
    pyproject, changelog, citation = Path("pyproject.toml"), Path("CHANGELOG.md"), Path("CITATION.cff")

    if command == "bump" and len(argv) == 3 and argv[2] in ("patch", "minor", "major"):
        version = semver_bump(read_version(pyproject.read_text()), argv[2])
        today = datetime.datetime.now(datetime.timezone.utc).date().isoformat()  # UTC, like CI
        changelog.write_text(release_changelog(changelog.read_text(), version, today))
        pyproject.write_text(set_version(pyproject.read_text(), version))
        files = "pyproject.toml and CHANGELOG.md"
        if citation.exists():
            citation.write_text(set_citation(citation.read_text(), version, today))
            files = "pyproject.toml, CHANGELOG.md and CITATION.cff"
        notebooks = sorted(Path("notebooks").glob("*.ipynb"))
        pinned = 0
        for nb in notebooks:
            old = nb.read_text(encoding="utf-8")
            new = pin_notebook_installs(old, version)
            if new != old:
                nb.write_text(new, encoding="utf-8")
                pinned += 1
        if pinned:
            files += f" (+ {pinned} notebook install pin(s))"
        if INSTRUCTOR_README.exists():
            INSTRUCTOR_README.write_text(pin_release_examples(INSTRUCTOR_README.read_text(encoding="utf-8"), version),
                                         encoding="utf-8")
            files += f" (+ {INSTRUCTOR_README})"
        print(f"Bumped to {version}. Commit {files}, and tick `{argv[2]}` in the PR.")
    elif command == "check":
        base = subprocess.run(["git", "show", f"{os.environ['BASE_SHA']}:pyproject.toml"],
                              capture_output=True, text=True, check=True).stdout
        problems = check(os.environ.get("PR_BODY", ""), base, pyproject.read_text(), changelog.read_text(),
                         citation.read_text() if citation.exists() else None)
        for problem in problems:
            print(f"::error::{problem}")
        if problems:
            return 1
        print("Release box, pyproject.toml, CHANGELOG.md and CITATION.cff agree.")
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
