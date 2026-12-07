#!/usr/bin/env python3
"""Validate a learner's pasted challenge JSON (schema, version, deterministic re-score).

    python tools/validate_challenge.py submission.json
    python tools/validate_challenge.py comment.md --entry my_challenges.py
    python tools/validate_challenge.py - --seeds 2027011 2027012 2027013 < pasted.txt
    python tools/validate_challenge.py submission.json --entry my_challenges.py --handle alice --json

Reads raw JSON or the ```json fenced block inside a GitHub Discussion comment, checks the
``arm-planning-is-not-magic/challenge-result/1`` schema and version, and deterministically re-scores
from the submitted ``scene_seeds`` (always re-scoring ``par``, and re-scoring ``my_challenges.py`` in an
isolated subprocess when ``--entry`` is given). Run untrusted entries inside Docker (``--network none``),
never directly on a maintainer's machine.
"""

import argparse
import hashlib
import json
import math
import os
import re
import statistics
import subprocess
import sys
import tempfile
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from exercises import challenges  # noqa: E402

TOP_KEYS = frozenset({"format", "course_version", "entry_sha256", "scene_seeds", "challenges", "environment"})
ENTRY_KEYS = frozenset({"score", "per_seed", "problem", "unit", "par"})
ENV_KEYS = frozenset({"python", "numpy", "machine", "system"})
CHALLENGE_SPECS = {name: (unit, decimals) for name, _label, unit, _scorer, _key, decimals in challenges.CHALLENGES}

SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
VERSION_RE = re.compile(r"^\d+\.\d+\.\d+(?:[.\-+][A-Za-z0-9.\-]+)?$")
HANDLE_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,37}[A-Za-z0-9])?$")
FENCE_RE = re.compile(r"```(?:json)?[ \t]*\r?\n(.*?)\r?\n[ \t]*```", re.DOTALL | re.IGNORECASE)

_RUNNER = textwrap.dedent("""
    import importlib
    import importlib.util
    import json
    import platform
    import sys
    from pathlib import Path

    seeds = tuple(json.loads(sys.argv[1]))
    entry_arg = sys.argv[2]
    out_file = Path(sys.argv[3])

    from exercises import challenges

    reference = importlib.import_module("exercises.solutions.my_challenges")
    par = challenges.score(reference, seeds)
    entry_scores = None
    if entry_arg:
        spec = importlib.util.spec_from_file_location("submitted_entry", entry_arg)
        if spec is None or spec.loader is None:
            raise RuntimeError(f"cannot load entry module: {entry_arg}")
        entry = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(entry)
        entry_scores = challenges.score(entry, seeds)

    out_file.write_text(json.dumps({
        "par": par,
        "entry": entry_scores,
        "scored_system": platform.system(),
    }), encoding="utf-8")
""")


def _is_number(value, *, integer_only: bool = False) -> bool:
    if isinstance(value, bool):
        return False
    if integer_only:
        return isinstance(value, int)
    return isinstance(value, (int, float)) and math.isfinite(value)


def _rounded_median(values: list, decimals: int):
    med = statistics.median(values)
    return int(round(med)) if decimals == 0 else round(med, decimals)


def extract_json(text: str) -> dict:
    """Parse raw JSON or extract the challenge JSON object from a Markdown fenced block."""
    stripped = text.strip()
    if not stripped:
        raise ValueError("empty input")
    try:
        parsed = json.loads(stripped)
    except json.JSONDecodeError:
        candidates = []
        for match in FENCE_RE.finditer(text):
            try:
                block = json.loads(match.group(1).strip())
            except json.JSONDecodeError:
                continue
            if isinstance(block, dict):
                candidates.append(block)
        if not candidates:
            raise ValueError("no valid challenge JSON object found in input")
        return next((c for c in candidates if "format" in c), candidates[0])
    if not isinstance(parsed, dict):
        raise ValueError("expected a JSON object")
    return parsed


def validate_handle(handle: str | None) -> list[str]:
    if handle is None:
        return []
    if not HANDLE_RE.fullmatch(handle):
        return [f"invalid GitHub handle: {handle!r}"]
    return []


def validate_schema(
    data: dict,
    *,
    expected_version: str | None = None,
    expected_seeds: list[int] | None = None,
    allow_public_seed: bool = False,
    allow_disqualified: bool = False,
) -> list[str]:
    """Check envelope schema, version, seeds, units, and median consistency."""
    errors = []
    if not isinstance(data, dict):
        return ["payload must be a JSON object"]

    missing = sorted(TOP_KEYS - set(data))
    extra = sorted(set(data) - TOP_KEYS)
    if missing:
        errors.append(f"missing top-level key(s): {', '.join(missing)}")
    if extra:
        errors.append(f"unexpected top-level key(s): {', '.join(extra)}")
    if errors:
        return errors

    if data["format"] != challenges.RESULT_FORMAT:
        errors.append(f"unsupported format {data['format']!r} (expected {challenges.RESULT_FORMAT!r})")

    version = data["course_version"]
    if not isinstance(version, str) or version == "unknown" or not VERSION_RE.fullmatch(version):
        errors.append(f"invalid course_version: {version!r}")
    elif expected_version is not None and version != expected_version:
        errors.append(f"course_version {version!r} does not match expected {expected_version!r}")

    sha = data["entry_sha256"]
    if not isinstance(sha, str) or not SHA256_RE.fullmatch(sha):
        errors.append(f"entry_sha256 must be 64 lowercase hex characters (got {sha!r})")

    seeds = data["scene_seeds"]
    if not isinstance(seeds, list) or not seeds:
        errors.append("scene_seeds must be a non-empty list of integers")
    elif any(not _is_number(s, integer_only=True) or s < 0 or s >= 2**32 for s in seeds):
        errors.append("each scene_seed must be an integer in [0, 2^32 - 1]")
    elif len(set(seeds)) != len(seeds):
        errors.append("scene_seeds must not contain duplicates")
    else:
        if not allow_public_seed and challenges.PUBLIC_SEED in seeds:
            errors.append("scene_seeds includes 0 (the public demo 00 scene is practice-only)")
        if expected_seeds is not None and seeds != list(expected_seeds):
            errors.append(f"scene_seeds {seeds} do not match expected {list(expected_seeds)}")

    env = data["environment"]
    if not isinstance(env, dict) or set(env) != ENV_KEYS or any(
        not isinstance(env[k], str) or not env[k].strip() for k in ENV_KEYS
    ):
        errors.append(f"environment must be an object with non-empty string keys {sorted(ENV_KEYS)}")

    chals = data["challenges"]
    if not isinstance(chals, dict) or set(chals) != set(CHALLENGE_SPECS):
        errors.append(f"challenges must have exact keys {sorted(CHALLENGE_SPECS)}")
        return errors

    n_seeds = len(seeds) if isinstance(seeds, list) else 0
    for name, (unit, decimals) in CHALLENGE_SPECS.items():
        item = chals[name]
        if not isinstance(item, dict) or set(item) != ENTRY_KEYS:
            errors.append(f"challenges[{name!r}] must have keys {sorted(ENTRY_KEYS)}")
            continue
        if item["unit"] != unit:
            errors.append(f"challenges[{name!r}].unit is {item['unit']!r} (expected {unit!r})")
        if not _is_number(item["par"], integer_only=(decimals == 0)) or item["par"] <= 0:
            errors.append(f"challenges[{name!r}].par must be a positive number (got {item['par']!r})")

        per_seed = item["per_seed"]
        if not isinstance(per_seed, list) or len(per_seed) != n_seeds:
            errors.append(f"challenges[{name!r}].per_seed must have length {n_seeds}")
            continue

        problem = item["problem"]
        if problem is not None:
            if not isinstance(problem, str) or not problem.strip():
                errors.append(f"challenges[{name!r}].problem must be null or a non-empty string")
            if item["score"] is not None or any(v is not None for v in per_seed):
                errors.append(f"challenges[{name!r}] has a problem so score and per_seed must be null")
            if not allow_disqualified:
                errors.append(f"challenges[{name!r}] is disqualified: {problem}")
            continue

        min_val = 0 if decimals == 0 else 1e-9
        if any(not _is_number(v, integer_only=(decimals == 0)) or v < min_val for v in per_seed):
            errors.append(f"challenges[{name!r}].per_seed contains invalid values: {per_seed!r}")
            continue
        if not _is_number(item["score"], integer_only=(decimals == 0)):
            errors.append(f"challenges[{name!r}].score must be numeric when problem is null")
            continue

        expected_med = _rounded_median(per_seed, decimals)
        tol = 0 if decimals == 0 else 1e-9
        if abs(item["score"] - expected_med) > tol:
            errors.append(
                f"challenges[{name!r}].score is {item['score']} but median of per_seed {per_seed} is {expected_med}"
            )

    return errors


def _score_in_subprocess(
    seeds: list[int],
    entry_path: Path | None = None,
    course_root: Path = ROOT,
    timeout: int = 120,
) -> dict:
    """Run challenges.score() for reference (and optional entry) in a clean subprocess."""
    env = {k: v for k, v in os.environ.items() if k not in ("EXERCISES_SOLUTIONS", "PYTHONPATH", "PYTHONSTARTUP")}
    env.update(
        PYTHONPATH=str(course_root),
        PYTHONDONTWRITEBYTECODE="1",
        PYTHONNOUSERSITE="1",
        MPLBACKEND="Agg",
        MPLCONFIGDIR=tempfile.gettempdir(),
    )
    with tempfile.TemporaryDirectory(prefix="validate-challenge-") as tmp:
        out_file = Path(tmp) / "scored.json"
        cmd = [
            sys.executable,
            "-c",
            _RUNNER,
            json.dumps(seeds),
            str(entry_path.resolve()) if entry_path is not None else "",
            str(out_file),
        ]
        try:
            run = subprocess.run(cmd, cwd=tmp, env=env, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"re-score timed out after {timeout} s") from exc
        if run.returncode != 0 or not out_file.exists():
            detail = (run.stderr or run.stdout or f"exit code {run.returncode}").strip()
            raise RuntimeError(f"re-score failed: {detail.splitlines()[-1] if detail else 'unknown error'}")
        return json.loads(out_file.read_text(encoding="utf-8"))


def _check_tolerance(actual: int, same_os: bool, cross_os_tolerance: int | None) -> int:
    if same_os:
        return 0
    return cross_os_tolerance if cross_os_tolerance is not None else max(5, round(0.01 * actual))


def rescore_submission(
    data: dict,
    *,
    entry_path: Path | None = None,
    course_root: Path = ROOT,
    timeout: int = 120,
    allow_disqualified: bool = False,
    cross_os_check_tolerance: int | None = None,
) -> tuple[list[str], list[str], dict]:
    """Deterministically re-score par (and entry, if given) on data['scene_seeds']."""
    errors: list[str] = []
    warnings: list[str] = []

    if entry_path is not None:
        if not entry_path.is_file():
            return [f"entry file not found: {entry_path}"], warnings, {}
        actual_sha = hashlib.sha256(entry_path.read_bytes()).hexdigest()
        if actual_sha != data["entry_sha256"]:
            return [
                f"entry_sha256 mismatch: file sha256 {actual_sha} != submitted {data['entry_sha256']}"
            ], warnings, {}

    try:
        scored = _score_in_subprocess(data["scene_seeds"], entry_path=entry_path, course_root=course_root, timeout=timeout)
    except RuntimeError as exc:
        return [str(exc)], warnings, {}

    submitted_os = data["environment"]["system"]
    scored_os = scored["scored_system"]
    same_os = submitted_os == scored_os
    if not same_os:
        warnings.append(
            f"submitted on {submitted_os}, re-scored on {scored_os}: fewest-checks allows BLAS rounding tolerance"
        )

    verified_challenges = {}
    for name, (unit, decimals) in CHALLENGE_SPECS.items():
        sub = data["challenges"][name]
        par_res = scored["par"][name]
        if par_res["problem"] is not None:
            errors.append(f"reference entry invalid for {name!r}: {par_res['problem']}")
            continue

        actual_par = par_res["score"]
        if decimals == 0:
            tol = _check_tolerance(actual_par, same_os, cross_os_check_tolerance)
            if abs(sub["par"] - actual_par) > tol:
                errors.append(f"challenges[{name!r}].par is {sub['par']} but re-scored par is {actual_par}")
            elif sub["par"] != actual_par:
                warnings.append(f"challenges[{name!r}].par: submitted {sub['par']}, scoring machine {actual_par}")
        elif abs(sub["par"] - actual_par) > 1e-4:
            errors.append(f"challenges[{name!r}].par is {sub['par']} but re-scored par is {actual_par}")

        verified = dict(sub)
        verified["par"] = actual_par

        if scored["entry"] is not None:
            ent_res = scored["entry"][name]
            if ent_res["problem"] != sub["problem"]:
                errors.append(
                    f"challenges[{name!r}].problem mismatch: submitted {sub['problem']!r}, re-scored {ent_res['problem']!r}"
                )
            elif ent_res["problem"] is not None:
                if not allow_disqualified:
                    errors.append(f"re-score disqualified {name!r}: {ent_res['problem']}")
            else:
                if decimals == 0:
                    tol = _check_tolerance(ent_res["score"], same_os, cross_os_check_tolerance)
                    if abs(sub["score"] - ent_res["score"]) > tol:
                        errors.append(
                            f"challenges[{name!r}].score is {sub['score']} but re-scored {ent_res['score']}"
                        )
                    elif sub["score"] != ent_res["score"]:
                        warnings.append(
                            f"challenges[{name!r}].score: submitted {sub['score']}, scoring machine {ent_res['score']}"
                        )
                    for i, (sv, av) in enumerate(zip(sub["per_seed"], ent_res["per_seed"])):
                        seed_tol = _check_tolerance(av, same_os, cross_os_check_tolerance)
                        if abs(sv - av) > seed_tol:
                            errors.append(
                                f"challenges[{name!r}].per_seed[{i}] is {sv} but re-scored {av}"
                            )
                else:
                    if abs(sub["score"] - ent_res["score"]) > 1e-4:
                        errors.append(
                            f"challenges[{name!r}].score is {sub['score']} but re-scored {ent_res['score']}"
                        )
                    for i, (sv, av) in enumerate(zip(sub["per_seed"], ent_res["per_seed"])):
                        if abs(sv - av) > 1e-4:
                            errors.append(
                                f"challenges[{name!r}].per_seed[{i}] is {sv} but re-scored {av}"
                            )
            verified["score"] = ent_res["score"]
            verified["per_seed"] = ent_res["per_seed"]
            verified["problem"] = ent_res["problem"]
        verified["unit"] = unit
        verified_challenges[name] = verified

    return errors, warnings, {"scored_system": scored_os, "challenges": verified_challenges}


def validate(
    text: str,
    *,
    entry_path: Path | None = None,
    expected_version: str | None = None,
    expected_seeds: list[int] | None = None,
    allow_public_seed: bool = False,
    allow_disqualified: bool = False,
    schema_only: bool = False,
    handle: str | None = None,
    course_root: Path = ROOT,
    timeout: int = 120,
    cross_os_check_tolerance: int | None = None,
) -> dict:
    """Validate pasted challenge JSON text and return a PII-free report dict."""
    errors = validate_handle(handle)
    warnings: list[str] = []
    data = None
    try:
        data = extract_json(text)
    except ValueError as exc:
        errors.append(str(exc))

    if data is not None:
        errors.extend(
            validate_schema(
                data,
                expected_version=expected_version,
                expected_seeds=expected_seeds,
                allow_public_seed=allow_public_seed,
                allow_disqualified=allow_disqualified,
            )
        )

    rescore_info: dict = {}
    if not errors and not schema_only:
        r_errors, r_warnings, rescore_info = rescore_submission(
            data,
            entry_path=entry_path,
            course_root=course_root,
            timeout=timeout,
            allow_disqualified=allow_disqualified,
            cross_os_check_tolerance=cross_os_check_tolerance,
        )
        errors.extend(r_errors)
        warnings.extend(r_warnings)

    return {
        "valid": not errors,
        "errors": errors,
        "warnings": warnings,
        "handle": handle,
        "format": data.get("format") if isinstance(data, dict) else None,
        "course_version": data.get("course_version") if isinstance(data, dict) else None,
        "scene_seeds": data.get("scene_seeds") if isinstance(data, dict) else None,
        "entry_sha256": data.get("entry_sha256") if isinstance(data, dict) else None,
        "entry_verified": bool(entry_path is not None and not errors and not schema_only),
        "submitted_system": data.get("environment", {}).get("system") if isinstance(data, dict) else None,
        "scored_system": rescore_info.get("scored_system"),
        "challenges": rescore_info.get("challenges") or (data.get("challenges") if isinstance(data, dict) else None),
    }


def _format_report(report: dict) -> str:
    if not report["valid"]:
        lines = ["INVALID challenge submission:"]
        lines.extend(f"  - {err}" for err in report["errors"])
        return "\n".join(lines)
    mode = "entry + par re-scored" if report["entry_verified"] else "schema + par re-scored"
    who = f"@{report['handle']} " if report["handle"] else ""
    lines = [
        f"VALID {who}({mode}; seeds={report['scene_seeds']}, version={report['course_version']}, "
        f"sha256={report['entry_sha256'][:12]}):"
    ]
    for w in report["warnings"]:
        lines.append(f"  ! {w}")
    for name, item in (report["challenges"] or {}).items():
        score_str = "invalid" if item["problem"] else str(item["score"])
        lines.append(f"  - {name:20s} {score_str} {item['unit']} (par {item['par']})")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("submission", help="path to JSON or Discussion Markdown file, or '-' for stdin")
    parser.add_argument("--entry", type=Path, help="learner's my_challenges.py for sha256 + full deterministic re-score")
    parser.add_argument("--seeds", type=int, nargs="+", metavar="SEED", help="require these exact scene_seeds")
    parser.add_argument("--course-version", help="require this exact course_version")
    parser.add_argument("--handle", help="optional GitHub handle to include in the validated record")
    parser.add_argument("--allow-public-seed", action="store_true", help="allow scene seed 0 (practice only)")
    parser.add_argument("--allow-disqualified", action="store_true", help="allow entries with a challenge problem")
    parser.add_argument("--schema-only", action="store_true", help="validate schema and version only (skip re-scoring)")
    parser.add_argument("--timeout", type=int, default=120, help="subprocess timeout in seconds (default: %(default)s)")
    parser.add_argument("--json", action="store_true", help="print the validated result as JSON")
    args = parser.parse_args(argv)

    text = sys.stdin.read() if args.submission == "-" else Path(args.submission).read_text(encoding="utf-8")
    report = validate(
        text,
        entry_path=args.entry,
        expected_version=args.course_version,
        expected_seeds=args.seeds,
        allow_public_seed=args.allow_public_seed,
        allow_disqualified=args.allow_disqualified,
        schema_only=args.schema_only,
        handle=args.handle,
        timeout=args.timeout,
    )
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        print(_format_report(report))
    return 0 if report["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
