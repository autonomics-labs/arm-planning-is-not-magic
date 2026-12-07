"""Tests for tools/validate_challenge.py (schema, version, and deterministic re-score)."""

import copy
import importlib.util
import json
import platform
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
ENTRY_REF = ROOT / "exercises" / "solutions" / "my_challenges.py"


def _load_validator():
    spec = importlib.util.spec_from_file_location("validate_challenge", ROOT / "tools" / "validate_challenge.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


vc = _load_validator()


def _sample_payload(*, version="1.2.0", seeds=(1,)):
    from exercises import challenges
    from exercises.solutions import my_challenges as ref

    scores = challenges.score(ref, seeds=seeds)
    data = json.loads(challenges.result_json(scores, scores, seeds, ENTRY_REF))
    data["course_version"] = version
    return data


@pytest.fixture(scope="module")
def valid_payload():
    return _sample_payload(seeds=(1,))


def test_extracts_raw_json_and_markdown_fenced_discussion_comment(valid_payload):
    raw = json.dumps(valid_payload)
    assert vc.extract_json(raw) == valid_payload

    comment = (
        "Here is my submission for this month!\n\n"
        "```json\n"
        f"{json.dumps(valid_payload, indent=2)}\n"
        "```\n\n"
        "Used RRT-Connect with 10 shortcut passes."
    )
    assert vc.extract_json(comment) == valid_payload


def test_rejects_bad_schema_and_version(valid_payload):
    # Wrong format version
    bad_fmt = copy.deepcopy(valid_payload)
    bad_fmt["format"] = "arm-planning-is-not-magic/challenge-result/99"
    assert any("unsupported format" in e for e in vc.validate_schema(bad_fmt))

    # Unknown or mismatched course_version
    bad_ver = copy.deepcopy(valid_payload)
    bad_ver["course_version"] = "unknown"
    assert any("invalid course_version" in e for e in vc.validate_schema(bad_ver))
    assert any("does not match expected" in e for e in vc.validate_schema(valid_payload, expected_version="1.2.0-rc1"))

    # Missing / extra top-level keys
    missing = copy.deepcopy(valid_payload)
    del missing["entry_sha256"]
    assert any("missing top-level" in e for e in vc.validate_schema(missing))

    extra = copy.deepcopy(valid_payload)
    extra["sneaky"] = True
    assert any("unexpected top-level" in e for e in vc.validate_schema(extra))

    # Bad sha256
    bad_sha = copy.deepcopy(valid_payload)
    bad_sha["entry_sha256"] = "not-a-sha"
    assert any("entry_sha256" in e for e in vc.validate_schema(bad_sha))

    # Public seed 0 rejected by default, allowed with flag
    pub = copy.deepcopy(valid_payload)
    pub["scene_seeds"] = [0]
    assert any("practice-only" in e for e in vc.validate_schema(pub))
    assert vc.validate_schema(pub, allow_public_seed=True) == []

    # Out-of-range seed or duplicate seed
    dup = copy.deepcopy(valid_payload)
    dup["scene_seeds"] = [1, 1]
    dup["challenges"]["fewest-checks"]["per_seed"] = [10, 10]
    assert any("duplicates" in e for e in vc.validate_schema(dup))

    huge = copy.deepcopy(valid_payload)
    huge["scene_seeds"] = [2**32]
    assert any("[0, 2^32 - 1]" in e for e in vc.validate_schema(huge))

    # Boolean masquerading as int
    bool_score = copy.deepcopy(valid_payload)
    bool_score["challenges"]["fewest-checks"]["score"] = True
    assert any("must be numeric" in e for e in vc.validate_schema(bool_score))


def test_rejects_tampered_median_or_unit(valid_payload):
    tampered_median = copy.deepcopy(valid_payload)
    tampered_median["challenges"]["fewest-checks"]["score"] -= 10
    assert any("median of per_seed" in e for e in vc.validate_schema(tampered_median))

    tampered_float_median = copy.deepcopy(valid_payload)
    tampered_float_median["challenges"]["shortest-path"]["score"] = round(
        tampered_float_median["challenges"]["shortest-path"]["score"] - 0.0001, 4
    )
    assert any("median of per_seed" in e for e in vc.validate_schema(tampered_float_median))

    bad_unit = copy.deepcopy(valid_payload)
    bad_unit["challenges"]["shortest-path"]["unit"] = "meters"
    assert any(".unit is" in e for e in vc.validate_schema(bad_unit))


def test_validates_github_handle(valid_payload):
    assert vc.validate_handle("octocat") == []
    assert vc.validate_handle("a") == []
    assert vc.validate_handle("bad handle with spaces") != []
    assert vc.validate_handle("-leading-dash") != []


def test_deterministic_rescore_catches_tampered_par_and_verifies_real_entry(valid_payload):
    # Full deterministic re-score of par + entry on seed 1
    report = vc.validate(
        json.dumps(valid_payload),
        entry_path=ENTRY_REF,
        expected_seeds=[1],
        handle="octocat",
        course_root=ROOT,
    )
    assert report["valid"], report["errors"]
    assert report["entry_verified"] is True
    assert report["handle"] == "octocat"
    assert report["scored_system"] == platform.system()

    # Tampered par (e.g. forged old par 428) fails re-score even without --entry
    tampered_par = copy.deepcopy(valid_payload)
    tampered_par["challenges"]["fewest-checks"]["par"] = 428
    par_report = vc.validate(json.dumps(tampered_par), course_root=ROOT)
    assert not par_report["valid"]
    assert any(".par is 428" in e for e in par_report["errors"])

    # Forged entry score (consistent median in JSON, but disagrees with actual entry re-score)
    forged = copy.deepcopy(valid_payload)
    forged["challenges"]["fewest-checks"]["per_seed"] = [12]
    forged["challenges"]["fewest-checks"]["score"] = 12
    forged_report = vc.validate(json.dumps(forged), entry_path=ENTRY_REF, course_root=ROOT)
    assert not forged_report["valid"]
    assert any(".score is 12" in e for e in forged_report["errors"])


def test_entry_sha256_mismatch_and_disqualified_entry_fail(valid_payload, tmp_path):
    other_entry = tmp_path / "my_challenges.py"
    other_entry.write_text(ENTRY_REF.read_text(encoding="utf-8") + "\n# modified\n", encoding="utf-8")
    mismatch = vc.validate(json.dumps(valid_payload), entry_path=other_entry, course_root=ROOT)
    assert not mismatch["valid"]
    assert any("entry_sha256 mismatch" in e for e in mismatch["errors"])

    # A cheating entry that ignores the scene and prints a fake pass still gets disqualified by the scorer
    bad_entry = tmp_path / "bad_entry.py"
    bad_entry.write_text(
        "def plan(state_space, q_start, q_goal):\n    return [q_start, q_goal]\n"
        "def time_path(path, v_max, a_max):\n    return [0.0, 1.0, 2.0], [path[0], path[0], path[-1]]\n",
        encoding="utf-8",
    )
    from exercises import challenges

    scores = challenges.score(
        type("E", (), {
            "plan": lambda s, a, b: [a, b],
            "time_path": lambda p, v, a: ([0.0, 1.0, 2.0], [p[0], p[0], p[-1]]),
        }),
        seeds=(1,),
    )
    par = challenges.score(importlib.import_module("exercises.solutions.my_challenges"), seeds=(1,))
    bad_json = challenges.result_json(scores, par, (1,), bad_entry)
    bad_report = vc.validate(bad_json, entry_path=bad_entry, course_root=ROOT)
    assert not bad_report["valid"]
    assert any("disqualified" in e for e in bad_report["errors"])


def test_cross_os_tolerance_allows_small_blas_delta_and_updates_authoritative_score(valid_payload):
    cross = copy.deepcopy(valid_payload)
    cross["environment"]["system"] = "Windows" if platform.system() != "Windows" else "Linux"
    cross["challenges"]["fewest-checks"]["per_seed"] = [cross["challenges"]["fewest-checks"]["per_seed"][0] + 1]
    cross["challenges"]["fewest-checks"]["score"] += 1
    cross["challenges"]["fewest-checks"]["par"] += 1

    report = vc.validate(json.dumps(cross), entry_path=ENTRY_REF, course_root=ROOT)
    assert report["valid"], report["errors"]
    assert report["warnings"]
    assert report["challenges"]["fewest-checks"]["score"] == valid_payload["challenges"]["fewest-checks"]["score"]
    assert report["challenges"]["fewest-checks"]["par"] == valid_payload["challenges"]["fewest-checks"]["par"]


def test_cli_accepts_stdin_markdown_and_outputs_clean_json(valid_payload):
    comment = f"My attempt:\n```json\n{json.dumps(valid_payload)}\n```\n"
    run = subprocess.run(
        [sys.executable, str(ROOT / "tools" / "validate_challenge.py"), "-", "--seeds", "1", "--json"],
        input=comment,
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=True,
    )
    out = json.loads(run.stdout)
    assert out["valid"] is True
    assert out["entry_verified"] is False
    assert out["scene_seeds"] == [1]

    fail = subprocess.run(
        [sys.executable, str(ROOT / "tools" / "validate_challenge.py"), "-", "--seeds", "2", "--schema-only"],
        input=comment,
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    assert fail.returncode == 1
    assert "INVALID" in fail.stdout
    assert "do not match expected [2]" in fail.stdout
