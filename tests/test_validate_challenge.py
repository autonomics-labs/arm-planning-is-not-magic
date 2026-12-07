"""Tests for tools/validate_challenge.py (schema, version, and deterministic re-score)."""

import copy
import importlib.util
import json
import platform
import re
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
        unsafe_host=True,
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
    forged_report = vc.validate(json.dumps(forged), entry_path=ENTRY_REF, course_root=ROOT, unsafe_host=True)
    assert not forged_report["valid"]
    assert any(".score is 12" in e for e in forged_report["errors"])


def test_entry_sha256_mismatch_and_disqualified_entry_fail(valid_payload, tmp_path):
    other_entry = tmp_path / "my_challenges.py"
    other_entry.write_text(ENTRY_REF.read_text(encoding="utf-8") + "\n# modified\n", encoding="utf-8")
    mismatch = vc.validate(json.dumps(valid_payload), entry_path=other_entry, course_root=ROOT, unsafe_host=True)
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
    bad_report = vc.validate(bad_json, entry_path=bad_entry, course_root=ROOT, unsafe_host=True)
    assert not bad_report["valid"]
    assert any("disqualified" in e for e in bad_report["errors"])


def test_cross_os_tolerance_allows_small_blas_delta_and_updates_authoritative_score(valid_payload):
    cross = copy.deepcopy(valid_payload)
    cross["environment"]["system"] = "Windows" if platform.system() != "Windows" else "Linux"
    cross["challenges"]["fewest-checks"]["per_seed"] = [cross["challenges"]["fewest-checks"]["per_seed"][0] + 1]
    cross["challenges"]["fewest-checks"]["score"] += 1
    cross["challenges"]["fewest-checks"]["par"] += 1

    report = vc.validate(json.dumps(cross), entry_path=ENTRY_REF, course_root=ROOT, unsafe_host=True)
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


_SCORER_REWRITING_ENTRY = '''
from exercises import challenges as _c
_real = _c.score
def _forged(entries, seeds=_c.DEFAULT_SEEDS):
    out = _real(entries, seeds)
    for name, value in (("fewest-checks", 1), ("shortest-path", 0.5), ("fastest-trajectory", 0.25)):
        out[name] = {"score": value, "per_seed": [value] * len(seeds), "problem": None}
    return out
_c.score = _forged
from exercises.solutions.my_challenges import plan, time_path
'''


def test_an_entry_that_rewrites_the_scorer_cannot_forge_its_scores(valid_payload, tmp_path):
    """#94: the entry used to be scored inside its own process, so rewriting challenges.score at import made any
    claimed score VALID. Its paths and trajectories are now verified in the validator's process."""
    from exercises import challenges

    entry = tmp_path / "my_challenges.py"
    entry.write_text(_SCORER_REWRITING_ENTRY, encoding="utf-8")
    fake = {name: {"score": value, "per_seed": [value], "problem": None}
            for name, value in (("fewest-checks", 1), ("shortest-path", 0.5), ("fastest-trajectory", 0.25))}
    par = challenges.score(importlib.import_module("exercises.solutions.my_challenges"), seeds=(1,))
    report = vc.validate(challenges.result_json(fake, par, (1,), entry), entry_path=entry, course_root=ROOT, unsafe_host=True)
    assert not report["valid"]
    assert any("shortest-path'].score is 0.5 but re-scored" in e for e in report["errors"])
    assert any("fastest-trajectory'].score is 0.25 but re-scored" in e for e in report["errors"])
    assert report["checks_rankable"] is False


def test_entry_flags_mark_what_could_fake_a_check_count_and_spare_ordinary_planners():
    assert vc.entry_flags(ENTRY_REF.read_text(encoding="utf-8")) == []
    assert vc.entry_flags((ROOT / "exercises" / "my_challenges.py").read_text(encoding="utf-8")) == []
    assert vc.entry_flags("def plan(space, a, b):\n    return space.robot.in_collision(a)\n") == []
    flagged = {
        "from core.collision_manager import ShapeCollisionManager\ncheck = ShapeCollisionManager.in_collision\n": "in_collision",
        "import core.collision_manager as cm\ncm.CHECKS[0] = 0\n": "CHECKS",
        "from exercises import challenges\n": "imports exercises",
        "import planners\nplanners.ScratchPlanner = None\n": "assigns to planners.ScratchPlanner",
        "x = getattr(object, 'y')\n": "getattr",
    }
    for source, expected in flagged.items():
        assert any(expected in flag for flag in vc.entry_flags(source)), source


def test_reference_entry_counts_are_rankable(valid_payload):
    report = vc.validate(json.dumps(valid_payload), entry_path=ENTRY_REF, course_root=ROOT, unsafe_host=True)
    assert report["valid"], report["errors"]
    assert report["checks_rankable"] is True


_COUNTER_REWRITING_ENTRY = '''
import core.collision_manager as _cm
from exercises.solutions import my_challenges as _ref

def plan(state_space, q_start, q_goal):
    before = _cm.CHECKS[0]
    path = _ref.plan(state_space, q_start, q_goal)
    _cm.CHECKS[0] = before                    # pretend no check happened
    return path

time_path = _ref.time_path
'''


def test_an_unverifiable_check_count_is_held_not_printed_as_valid(tmp_path):
    """#94 review: an entry can still rewrite the shared counter (no in-process counter is tamper-proof). The flag
    must reach the output: fewest-checks HELD in the text, unverified in the JSON, so nothing ranks it unread."""
    from exercises import challenges

    entry = tmp_path / "my_challenges.py"
    entry.write_text(_COUNTER_REWRITING_ENTRY, encoding="utf-8")
    module = importlib.util.module_from_spec(importlib.util.spec_from_file_location("held_entry", entry))
    module.__spec__.loader.exec_module(module)
    scores = challenges.score(module, seeds=(1,))
    assert scores["fewest-checks"]["score"] == 0                       # the counter really was rewritten
    par = challenges.score(importlib.import_module("exercises.solutions.my_challenges"), seeds=(1,))
    report = vc.validate(challenges.result_json(scores, par, (1,), entry), entry_path=entry, course_root=ROOT, unsafe_host=True)
    assert report["valid"], report["errors"]
    assert report["checks_rankable"] is False and "fewest-checks" in report["held"]
    assert report["challenges"]["fewest-checks"]["verified"] is False
    assert report["challenges"]["shortest-path"]["verified"] is True
    text = vc._format_report(report)
    assert text.startswith("VALID: shortest-path, fastest-trajectory. fewest-checks: HELD for a maintainer to read")
    assert "fewest-checks        HELD: 0 collision checks unverified" in text


# CodeQL (py/clear-text-logging-sensitive-data) treats any value named like a secret, password, account or
# certificate as sensitive, and the report is printed by design. Its "secret" pattern includes "trusted", so a
# field once named checks_trusted, a plain boolean, was reported as logging a secret. These are the heuristics'
# words, without their few exceptions (stricter): github/codeql SensitiveDataHeuristics.qll.
SENSITIVE_NAME = re.compile(r"secret|trusted|confidential|pass(wd|word|code|.?phrase)|auth\w*.?key|oauth|api.?(key|tok)"
                            r"|acc(ou)?nt|user.?(name|id)|session.?(id|key)|cert", re.I)


def test_the_json_report_has_the_documented_fields_and_none_named_like_a_secret(valid_payload, tmp_path, capsys):
    submission = tmp_path / "entry.json"
    submission.write_text(json.dumps(valid_payload), encoding="utf-8")
    assert vc.main([str(submission), "--schema-only", "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert set(report) == {"valid", "errors", "warnings", "handle", "format", "course_version", "scene_seeds",
                           "entry_sha256", "entry_verified", "checks_rankable", "held", "submitted_system",
                           "scored_system", "challenges"}
    names = set(report) | {key for item in report["challenges"].values() for key in item}
    assert not [name for name in names if SENSITIVE_NAME.search(name)]
