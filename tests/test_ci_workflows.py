"""The macOS workflows' contract: every pull request, nightly on master (not on push), and a failure there reported
in one ci-nightly issue instead of a red X on master's commit (MAINTAINING.md, "The scheduled runs")."""

import os
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
WORKFLOWS = ROOT / ".github" / "workflows"
SCRIPT = ROOT / ".github" / "scripts" / "nightly_issue.sh"
NIGHTLY = {"ci-macos.yml": ("test", ["test (macos-latest, 3.12)"]),
           "ci-toppra-source.yml": ("toppra-0-6-3", ["macos-15", "ubuntu-24.04-arm"])}


def _load(name):
    workflow = yaml.safe_load((WORKFLOWS / name).read_text(encoding="utf-8"))
    return workflow, workflow.get("on", workflow.get(True))     # YAML 1.1 reads the key `on` as True


@pytest.mark.parametrize("name", NIGHTLY)
def test_runs_on_pull_requests_and_nightly_not_on_push(name):
    workflow, on = _load(name)
    assert "push" not in on, "a push to master must not start a macOS run (a cancelled one put a red X on the commit)"
    assert on["pull_request"]["branches"] == ["master", "main"]
    assert "workflow_dispatch" in on
    minute, hour, *days = on["schedule"][0]["cron"].split()
    assert days == ["*", "*", "*"] and minute != "0", "nightly, off the top of the hour"


@pytest.mark.parametrize("name", NIGHTLY)
def test_on_master_a_failing_step_reports_instead_of_failing(name):
    workflow, _ = _load(name)
    job_id, _ = NIGHTLY[name]
    job = workflow["jobs"][job_id]
    assert "pull_request" in workflow["env"]["ON_MASTER"] and "refs/heads/master" in workflow["env"]["ON_MASTER"]
    checks = [step for step in job["steps"] if "run" in step and step.get("id") != "result"]
    assert checks and all(step.get("continue-on-error") == "${{ env.ON_MASTER == 'true' }}" for step in checks)
    assert any(step.get("id") == "result" for step in job["steps"])
    report = workflow["jobs"]["report"]
    assert report["needs"] == job_id and "always()" in report["if"] and "refs/heads/master" in report["if"]
    assert report["permissions"] == {"contents": "read", "issues": "write"}
    assert workflow["permissions"] == {"contents": "read"}                 # only the report job can write (issues)
    assert "nightly_issue.sh" in report["steps"][-1]["run"]
    assert report["steps"][-1]["env"]["GH_TOKEN"] == "${{ github.token }}"  # the default token: no new secret


def test_the_check_names_and_the_toppra_timeout():
    ci_macos, _ = _load("ci-macos.yml")
    assert ci_macos["jobs"]["test"]["name"] == "test (macos-latest, 3.12)"  # the name branch settings refer to
    toppra, _ = _load("ci-toppra-source.yml")
    assert toppra["jobs"]["toppra-0-6-3"]["strategy"]["matrix"]["os"] == NIGHTLY["ci-toppra-source.yml"][1]
    assert toppra["jobs"]["toppra-0-6-3"]["timeout-minutes"] == 5           # ~3x the measured p90 (1.7 min)


def test_post_merge_waits_for_ci_only():
    _, on = _load("post-merge.yml")
    assert on["workflow_run"]["workflows"] == ["CI"]


@pytest.mark.skipif(not shutil.which("bash"), reason="needs bash")
@pytest.mark.parametrize("results, open_issue, expected", [
    ("macos-15=success ubuntu-24.04-arm=success", "", []),
    ("macos-15=success ubuntu-24.04-arm=success", "42", ["issue close 42"]),
    ("macos-15=failure ubuntu-24.04-arm=success", "", ["label create ci-nightly", "issue create"]),
    ("macos-15=failure ubuntu-24.04-arm=success", "42", ["issue comment 42"]),
    ("macos-latest=none", "", ["label create ci-nightly", "issue create"]),
])
def test_nightly_issue_opens_updates_and_closes(tmp_path, results, open_issue, expected):
    fake = tmp_path / "gh"
    fake.write_text('#!/usr/bin/env bash\necho "$*" >> "$GHLOG"\n'
                    'if [ "$1 $2" = "issue list" ] && [ -n "$OPEN" ]; then echo "$OPEN"; fi\n')
    fake.chmod(0o755)
    log = tmp_path / "log"
    env = os.environ | {"PATH": f"{tmp_path}{os.pathsep}{os.environ['PATH']}", "GHLOG": str(log), "OPEN": open_issue}
    run = subprocess.run(["bash", str(SCRIPT), "toppra from source", results, "https://example.test/run/1"],
                         env=env, capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    calls = [line for line in log.read_text().splitlines() if not line.startswith("issue list")]
    actions = [call for call in calls if call.startswith(("issue ", "label "))]
    assert [a for a in actions if any(a.startswith(e) for e in expected)] == actions and len(actions) == len(expected)
    if "issue create" in expected:
        create = next(call for call in calls if call.startswith("issue create"))
        assert "--title Nightly on master: toppra from source didn't pass" in create and "--label ci-nightly" in create
        assert ("no runner" in log.read_text()) == results.endswith("=none")
