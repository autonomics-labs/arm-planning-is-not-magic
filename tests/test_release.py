"""Tests for the release helper (.github/scripts/release.py).

The version bump travels inside the pull request (so CI never pushes to master),
CI checks that it matches the PR's checked box, and after merge CI only tags and
publishes the version that is already in pyproject.toml.
"""

import importlib.util
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("release", ROOT / ".github" / "scripts" / "release.py")
release = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(release)

TEMPLATE = (ROOT / ".github" / "PULL_REQUEST_TEMPLATE.md").read_text()
PYPROJECT = '[project]\nname = "x"\nversion = "0.6.2"\n\n[tool.x]\nversion = "9.9.9"\n'
CHANGELOG = (
    "# Changelog\n\nIntro.\n\n## [Unreleased]\n\n- Fix A (#1)\n- Add B (#2)\n\n\n"
    "## [0.6.2] - 2026-12-07\n\n- Old\n"
)


def _check(body, label):
    return body.replace(f"- [ ] `{label}`", f"- [x] `{label}`")


# --- which release does the PR ask for? -------------------------------------

def test_unchecked_template_requests_no_release():
    assert release.parse_bump(TEMPLATE) is None


def test_none_box_requests_no_release():
    assert release.parse_bump(_check(TEMPLATE, "none")) is None


@pytest.mark.parametrize("label", ["patch", "minor", "major"])
def test_single_checked_box_is_used(label):
    assert release.parse_bump(_check(TEMPLATE, label)) == label


def test_uppercase_x_is_accepted():
    assert release.parse_bump(TEMPLATE.replace("- [ ] `minor`", "- [X] `minor`")) == "minor"


@pytest.mark.parametrize("labels", [("patch", "major"), ("none", "minor")])
def test_more_than_one_checked_box_is_an_error(labels):
    body = _check(_check(TEMPLATE, labels[0]), labels[1])
    with pytest.raises(ValueError, match="more than one"):
        release.parse_bump(body)


def test_empty_body_requests_no_release():
    assert release.parse_bump("") is None
    assert release.parse_bump(None) is None


# --- version and changelog edits (what `release.py bump` does) --------------

@pytest.mark.parametrize("bump, expected", [("patch", "1.2.4"), ("minor", "1.3.0"), ("major", "2.0.0")])
def test_semver_bump(bump, expected):
    assert release.semver_bump("1.2.3", bump) == expected


def test_set_version_only_touches_project_version():
    text = release.set_version(PYPROJECT, "0.7.0")
    assert release.read_version(text) == "0.7.0"
    assert 'version = "9.9.9"' in text


def test_release_changelog_moves_unreleased_entries_into_a_new_section():
    out = release.release_changelog(CHANGELOG, "0.7.0", "2026-12-08")
    assert out.index("## [Unreleased]") < out.index("## [0.7.0] - 2026-12-08") < out.index("## [0.6.2]")
    assert release.changelog_section(out, "0.7.0") == "- Fix A (#1)\n- Add B (#2)"
    assert release.changelog_section(out, "Unreleased") is None, "Unreleased starts empty again"
    assert out.startswith("# Changelog\n\nIntro.\n\n")


def test_pin_notebook_installs_sets_and_updates_release_tag():
    unpinned = '%pip install -q "arm-planning-is-not-magic @ git+https://github.com/autonomics-labs/arm-planning-is-not-magic.git"'
    pinned = release.pin_notebook_installs(unpinned, "1.2.0")
    assert pinned.endswith('arm-planning-is-not-magic.git@v1.2.0"')
    assert release.pin_notebook_installs(pinned, "1.3.0").endswith('arm-planning-is-not-magic.git@v1.3.0"')


def test_the_instructor_kit_pins_classes_to_the_current_release():
    """Its examples once pinned v1.3.0, which can't grade with a class seed (1.4.0 or later): the bump keeps them on
    the release being made."""
    version = release.read_version((ROOT / "pyproject.toml").read_text())
    kit = (ROOT / "instructor" / "README.md").read_text(encoding="utf-8")
    assert set(re.findall(r"\bv\d+\.\d+\.\d+\b", kit)) == {f"v{version}"}
    assert release.pin_release_examples("template v1.4.0 at course-at-v1.4.0", "1.4.1") == \
        "template v1.4.1 at course-at-v1.4.1"


def test_release_changelog_refuses_an_empty_unreleased_section():
    empty = "# Changelog\n\n## [Unreleased]\n\n\n## [0.6.2] - 2026-12-07\n\n- Old\n"
    with pytest.raises(ValueError, match="Unreleased"):
        release.release_changelog(empty, "0.7.0", "2026-12-08")


def test_template_tells_contributors_how_to_bump():
    assert "release.py bump" in TEMPLATE
    assert re.search(r"- \[ \] `none`", TEMPLATE)


# --- the CI check on every pull request ---------------------------------------

def _bumped(version):
    return release.set_version(PYPROJECT, version), release.release_changelog(CHANGELOG, version, "2026-12-08")


def test_check_passes_for_a_matching_bump():
    head_pyproject, head_changelog = _bumped("0.7.0")
    assert release.check(_check(TEMPLATE, "minor"), PYPROJECT, head_pyproject, head_changelog) == []


def test_check_passes_when_no_release_and_version_unchanged():
    assert release.check(TEMPLATE, PYPROJECT, PYPROJECT, CHANGELOG) == []


@pytest.mark.parametrize("body_label, head_version, problem", [
    ("minor", "0.6.2", "pyproject.toml"),        # box checked, bump forgotten
    ("minor", "0.6.3", "pyproject.toml"),        # wrong kind of bump
    (None, "0.7.0", "no version box"),           # version bumped without a box
])
def test_check_reports_mismatches(body_label, head_version, problem):
    body = _check(TEMPLATE, body_label) if body_label else TEMPLATE
    head_pyproject = release.set_version(PYPROJECT, head_version)
    problems = release.check(body, PYPROJECT, head_pyproject, CHANGELOG)
    assert any(problem in p for p in problems), problems


def test_check_requires_a_changelog_section_for_the_new_version():
    head_pyproject = release.set_version(PYPROJECT, "0.7.0")
    problems = release.check(_check(TEMPLATE, "minor"), PYPROJECT, head_pyproject, CHANGELOG)
    assert any("CHANGELOG.md" in p for p in problems), problems


DEPENDABOT_BODY = """Bumps [numpy](https://github.com/numpy/numpy) from 2.2.6 to 2.3.0.
<details>
<summary>Release notes</summary>
<ul><li>Fixes and improvements</li></ul>
</details>

Dependabot will resolve any conflicts with this PR as long as you don't alter it yourself.
"""


def test_check_lets_dependabot_prs_through():
    """Dependabot can't tick a box or bump the version; it must still pass release-check.

    No box checked + version unchanged counts as `none`, even when Dependabot edits
    other lines of pyproject.toml (a dependency pin) and leaves CHANGELOG.md alone.
    """
    head_pyproject = PYPROJECT.replace('name = "x"', 'name = "x"\ndependencies = ["numpy>=2.3"]')
    assert release.check(DEPENDABOT_BODY, PYPROJECT, head_pyproject, CHANGELOG) == []
    assert release.check(None, PYPROJECT, head_pyproject, CHANGELOG) == []


# --- CITATION.cff stays in step with pyproject.toml ----------------------------

CITATION = (
    'cff-version: 1.2.0\ntitle: "X"\nauthors:\n  - given-names: A\n    family-names: B\n'
    'version: "0.6.2"\ndate-released: "2026-12-07"\nkeywords:\n  - robotics\n'
)


def test_read_citation_accepts_quoted_and_bare_values():
    assert release.read_citation(CITATION) == ("0.6.2", "2026-12-07")
    assert release.read_citation("version: 0.4.0\ndate-released: 2026-01-02\n") == ("0.4.0", "2026-01-02")
    assert release.read_citation("title: no version here\n") == (None, None)


def test_set_citation_changes_only_version_and_date():
    out = release.set_citation(CITATION, "0.7.0", "2026-12-08")
    assert release.read_citation(out) == ("0.7.0", "2026-12-08")
    assert out.replace('"0.7.0"', '"0.6.2"').replace('"2026-12-08"', '"2026-12-07"') == CITATION


def test_set_citation_refuses_a_file_without_the_fields():
    with pytest.raises(ValueError, match="version"):
        release.set_citation("title: X\n", "0.7.0", "2026-12-08")


def test_check_passes_when_the_citation_matches_the_bump():
    head_pyproject, head_changelog = _bumped("0.7.0")
    head_citation = release.set_citation(CITATION, "0.7.0", "2026-12-08")
    assert release.check(_check(TEMPLATE, "minor"), PYPROJECT, head_pyproject, head_changelog, head_citation) == []


@pytest.mark.parametrize("body_label, head_version, cited", [
    ("minor", "0.7.0", "0.6.2"),   # bumped pyproject.toml by hand and forgot CITATION.cff
    (None, "0.6.2", "0.4.0"),      # no release at all, but the citation has drifted (what happened up to 1.0.0)
])
def test_check_reports_a_citation_that_disagrees(body_label, head_version, cited):
    body = _check(TEMPLATE, body_label) if body_label else TEMPLATE
    head_pyproject, head_changelog = _bumped(head_version) if body_label else (PYPROJECT, CHANGELOG)
    head_citation = release.set_citation(CITATION, cited, "2026-12-07")
    problems = release.check(body, PYPROJECT, head_pyproject, head_changelog, head_citation)
    assert any("CITATION.cff" in p and cited in p for p in problems), problems


def test_the_repository_cites_its_own_version():
    """The real files: GitHub's "Cite this repository" must show the version pyproject.toml releases."""
    version = release.read_version((ROOT / "pyproject.toml").read_text())
    assert release.read_citation((ROOT / "CITATION.cff").read_text())[0] == version


def test_bump_updates_all_three_files(tmp_path, monkeypatch):
    (tmp_path / "pyproject.toml").write_text(PYPROJECT)
    (tmp_path / "CHANGELOG.md").write_text(CHANGELOG)
    (tmp_path / "CITATION.cff").write_text(CITATION)
    monkeypatch.chdir(tmp_path)
    assert release.main(["release.py", "bump", "minor"]) == 0
    assert release.read_version((tmp_path / "pyproject.toml").read_text()) == "0.7.0"
    assert release.changelog_section((tmp_path / "CHANGELOG.md").read_text(), "0.7.0") == "- Fix A (#1)\n- Add B (#2)"
    version, date = release.read_citation((tmp_path / "CITATION.cff").read_text())
    assert version == "0.7.0" and re.fullmatch(r"\d{4}-\d{2}-\d{2}", date)
