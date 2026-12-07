"""Tests for the post-merge release script (.github/scripts/post_merge.py)."""

import importlib.util
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "post_merge", ROOT / ".github" / "scripts" / "post_merge.py"
)
post_merge = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(post_merge)

TEMPLATE = (ROOT / ".github" / "PULL_REQUEST_TEMPLATE.md").read_text()


def _check(body, label):
    return body.replace(f"- [ ] `{label}`", f"- [x] `{label}`")


# --- bump type -------------------------------------------------------------

def test_unchecked_template_requests_no_bump():
    # Regression: the bare-backtick fallback used to match "- [ ] `patch`".
    assert post_merge.parse_bump(TEMPLATE) is None


@pytest.mark.parametrize("label", ["patch", "minor", "major"])
def test_single_checked_box_is_used(label):
    assert post_merge.parse_bump(_check(TEMPLATE, label)) == label


def test_uppercase_x_is_accepted():
    assert post_merge.parse_bump(TEMPLATE.replace("- [ ] `minor`", "- [X] `minor`")) == "minor"


def test_multiple_checked_boxes_is_an_error():
    body = _check(_check(TEMPLATE, "patch"), "major")
    with pytest.raises(ValueError, match="more than one"):
        post_merge.parse_bump(body)


def test_empty_body_requests_no_bump():
    assert post_merge.parse_bump("") is None
    assert post_merge.parse_bump(None) is None


# --- version ---------------------------------------------------------------

@pytest.mark.parametrize(
    "bump, expected", [("patch", "1.2.4"), ("minor", "1.3.0"), ("major", "2.0.0")]
)
def test_semver_bump(bump, expected):
    assert post_merge.semver_bump("1.2.3", bump) == expected


def test_bump_pyproject_only_touches_project_version():
    text = '[project]\nname = "x"\nversion = "0.3.0"\n\n[tool.x]\nversion = "9.9.9"\n'
    new_text, new_version = post_merge.bump_pyproject(text, "minor")
    assert new_version == "0.4.0"
    assert 'version = "0.4.0"' in new_text
    assert 'version = "9.9.9"' in new_text


# --- changelog -------------------------------------------------------------

def test_template_placeholder_changelog_is_empty():
    # Regression: the template's lone "- " bullet used to be written to CHANGELOG.md.
    assert post_merge.changelog_entries(TEMPLATE) is None


def test_changelog_entries_are_extracted():
    body = re.sub(r"```changelog.*?```", "```changelog\n- Fix A\n- Add B\n```", TEMPLATE, flags=re.S)
    assert post_merge.changelog_entries(body) == "- Fix A\n- Add B"


def test_insert_changelog_goes_above_latest_release():
    changelog = "# Changelog\n\nIntro.\n\n## [0.2.2] - 2026-05-31\n\n- Old\n"
    out = post_merge.insert_changelog(changelog, "0.3.0", "2026-06-03", "- New")
    assert out.index("## [0.3.0] - 2026-06-03\n\n- New") < out.index("## [0.2.2]")
    assert out.startswith("# Changelog\n\nIntro.\n\n")


def test_insert_changelog_keeps_unreleased_on_top():
    changelog = "# Changelog\n\n## [Unreleased]\n\n## [0.4.0] - 2026-12-07\n\n- Old\n"
    out = post_merge.insert_changelog(changelog, "0.5.0", "2026-12-08", "- New")
    assert out.index("## [Unreleased]") < out.index("## [0.5.0]") < out.index("## [0.4.0]")
