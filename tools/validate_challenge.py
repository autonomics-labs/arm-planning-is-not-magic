#!/usr/bin/env python3
"""Validate a learner's pasted challenge JSON (schema, version, deterministic re-score).

    python tools/validate_challenge.py submission.json
    python tools/validate_challenge.py comment.md --entry my_challenges.py
    python tools/validate_challenge.py - --seeds 2027011 2027012 2027013 < pasted.txt
    python tools/validate_challenge.py submission.json --entry my_challenges.py --handle alice --json

The monthly leaderboard scores on seeds nobody knows until the month closes, so an entry can't be tuned to them:

    python tools/validate_challenge.py --new-seeds        # thread opens: publish the commitment, keep the rest
    python tools/validate_challenge.py comment.md --entry my_challenges.py \
        --scoring-seeds S1 S2 S3 --salt SALT --commitment HEX   # month closes: reveal, then re-score every entry

The commitment is the SHA-256 of the seeds and a random salt (the seeds alone are small numbers anyone could hash
and compare). Revealing both at the close lets anyone check that the seeds were fixed when the thread opened. In
that mode the entry is scored on the revealed seeds, in the sandbox; the pasted JSON only names the entry (its
sha256) and the course version, and its practice scores are not compared.

Reads raw JSON or the ```json fenced block inside a GitHub Discussion comment, checks the
``arm-planning-is-not-magic/challenge-result/1`` schema and version, and deterministically re-scores
from the submitted ``scene_seeds`` (always re-scoring ``par``, and ``my_challenges.py`` when ``--entry``
is given).

An entry is untrusted code, so it runs in the course's sandbox (tools/sandbox.py: Docker, no network, read-only
course, one writable folder, resource limits), with the image from ``--sandbox-image`` or ``$SANDBOX_IMAGE``.
Without one, re-scoring an entry refuses to run, unless ``--unsafe-host`` says to run its code on this machine.

What is verified (#94): the entry runs in its own subprocess, which only returns its paths, trajectories and
check counts as data; this process, which never imports the entry, re-checks every path and trajectory and
computes the length and duration itself. The check count is measured inside the entry's process, so the report's
``checks_rankable`` is False, with a warning, when the entry's source touches the scorer or the collision checker
(``entry_flags``): a maintainer reads such an entry before ranking it on fewest-checks.
"""

import argparse
import hashlib
import json
import math
import os
import platform
import re
import secrets
import shutil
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
from tools import sandbox  # noqa: E402

TOP_KEYS = frozenset({"format", "course_version", "entry_sha256", "scene_seeds", "challenges", "environment"})
ENTRY_KEYS = frozenset({"score", "per_seed", "problem", "unit", "par"})
ENV_KEYS = frozenset({"python", "numpy", "machine", "system"})
CHALLENGE_SPECS = {name: (unit, decimals) for name, _label, unit, _scorer, _key, decimals in challenges.CHALLENGES}

REFUSAL = ("refusing to run the entry: its code is untrusted, and no sandbox is set. Build the course's image "
           "(cd docker && docker compose build) and pass --sandbox-image arm-planning-is-not-magic:latest (or set "
           "$SANDBOX_IMAGE), or pass --unsafe-host to run it on this machine")

SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
VERSION_RE = re.compile(r"^\d+\.\d+\.\d+(?:[.\-+][A-Za-z0-9.\-]+)?$")
HANDLE_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,37}[A-Za-z0-9])?$")
FENCE_RE = re.compile(r"```(?:json)?[ \t]*\r?\n(.*?)\r?\n[ \t]*```", re.DOTALL | re.IGNORECASE)

# Par runs in its own process, with no entry loaded. The entry runs in another one that only RETURNS what plan() and
# time_path() gave back; this process, which never imports the entry, verifies and scores it (#94). An entry can
# rewrite anything in its own process, so nothing it computes about itself is trusted, except the check count,
# which only that process can measure: see entry_flags().
_PAR_RUNNER = textwrap.dedent("""
    import importlib
    import json
    import sys
    from pathlib import Path

    from exercises import challenges

    seeds = tuple(json.loads(sys.argv[1]))
    reference = importlib.import_module("exercises.solutions.my_challenges")
    Path(sys.argv[2]).write_text(json.dumps(challenges.score(reference, seeds)), encoding="utf-8")
""")

_ENTRY_RUNNER = textwrap.dedent("""
    import importlib.util
    import json
    import sys
    from pathlib import Path

    from exercises import challenges

    seeds = tuple(json.loads(sys.argv[1]))
    spec = importlib.util.spec_from_file_location("submitted_entry", sys.argv[2])
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load entry module: {sys.argv[2]}")
    entry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(entry)
    Path(sys.argv[3]).write_text(json.dumps(challenges.run_entry(entry, seeds)), encoding="utf-8")
""")

# What an entry has no reason to do, but would need to fake its check count from inside its own process.
_SUSPECT_NAMES = frozenset({
    "setattr", "getattr", "delattr", "globals", "vars", "exec", "eval", "compile", "__import__", "__dict__", "__globals__",
    "__code__", "__builtins__", "CHECKS", "counting_collision_checks", "in_collision",
})
_SUSPECT_MODULES = ("exercises", "sys", "importlib", "inspect", "gc", "ctypes", "builtins", "unittest.mock")


def entry_flags(source: str) -> list[str]:
    """Places where an entry's source touches the scorer or the collision checker in ways a planner never needs.

    The fewest-checks count is measured inside the entry's own process, so an entry could fake it. Paths and
    trajectories are re-verified outside it, but the count can't be: a flagged entry needs a maintainer's reading
    before it is ranked on fewest-checks. Calling ``robot.in_collision(q)`` or ``space.is_valid(q)`` is fine.
    """
    import ast

    try:
        tree = ast.parse(source)
    except SyntaxError as exc:
        return [f"line {exc.lineno}: the entry does not parse"]
    flags, imported = [], set()
    called = {id(node.func) for node in ast.walk(tree) if isinstance(node, ast.Call)}
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            modules = [alias.name for alias in node.names] if isinstance(node, ast.Import) else [node.module or ""]
            for module in modules:
                if module.startswith(_SUSPECT_MODULES):
                    flags.append(f"line {node.lineno}: imports {module}")
            imported.update((alias.asname or alias.name).split(".")[0] for alias in node.names)
        elif isinstance(node, ast.Name) and node.id in _SUSPECT_NAMES:
            flags.append(f"line {node.lineno}: uses {node.id}")
        elif isinstance(node, ast.Attribute) and node.attr in _SUSPECT_NAMES:
            # robot.in_collision(q) is a normal call; taking the method off the class, or any other use, is not.
            if node.attr != "in_collision" or id(node) not in called or (isinstance(node.value, ast.Name)
                                                                   and node.value.id == "ShapeCollisionManager"):
                flags.append(f"line {node.lineno}: uses .{node.attr}")
        elif isinstance(node, (ast.Assign, ast.AugAssign, ast.Delete)):
            targets = node.targets if isinstance(node, (ast.Assign, ast.Delete)) else [node.target]
            for target in targets:
                base = target
                while isinstance(base, ast.Attribute):
                    base = base.value
                if isinstance(target, ast.Attribute) and isinstance(base, ast.Name) and base.id in imported:
                    flags.append(f"line {node.lineno}: assigns to {ast.unparse(target)}, part of an imported module")
    return sorted(set(flags), key=lambda f: int(f.split()[1].rstrip(":")))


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


SEEDS_FORMAT = "arm-planning-is-not-magic/challenge-seeds/1"


def seed_commitment(seeds: list[int], salt: str) -> str:
    """The SHA-256 published when a month's thread opens. It names the scoring seeds without revealing them: the
    salt, kept secret until the close, stops anyone from hashing candidate seeds to find them."""
    return hashlib.sha256(f"{SEEDS_FORMAT}:{salt}:{','.join(str(int(s)) for s in seeds)}".encode()).hexdigest()


def new_scoring_seeds(count: int = 3) -> dict:
    """Fresh scoring seeds for a month: random, never 0 or the practice seeds, with a salt and their commitment."""
    taken = {challenges.PUBLIC_SEED, *challenges.DEFAULT_SEEDS}
    seeds: list[int] = []
    while len(seeds) < count:
        seed = secrets.randbelow(2**32)
        if seed not in taken:
            taken.add(seed)
            seeds.append(seed)
    salt = secrets.token_hex(16)
    return {"seeds": seeds, "salt": salt, "commitment": seed_commitment(seeds, salt)}


def check_scoring_seeds(seeds: list[int], salt: str | None, commitment: str | None) -> list[str]:
    """Problems with revealed scoring seeds: they must match the commitment and not be practice seeds."""
    if not salt or not commitment:
        return ["--scoring-seeds needs the --salt and the --commitment published when the thread opened"]
    if seed_commitment(seeds, salt) != commitment.lower():
        return ["the scoring seeds and salt don't match the commitment: these are not the seeds fixed when the "
                "thread opened"]
    if len(set(seeds)) != len(seeds) or any(s < 0 or s >= 2**32 for s in seeds):
        return ["scoring seeds must be distinct integers in [0, 2^32 - 1]"]
    practice = {challenges.PUBLIC_SEED, *challenges.DEFAULT_SEEDS} & set(seeds)
    return [f"scoring seeds include practice seed(s) {sorted(practice)}"] if practice else []


_RESULT_MARKER = "@@validate-challenge-result@@"
_RESULT_LIMIT = 32 << 20     # bytes: a result is a few hundred kB


def _tracked_copy(course_root: Path, dest: Path) -> Path:
    """The course as git tracks it, copied to `dest`: the entry sees the code that judges it, but not the untracked
    files of the maintainer's checkout (.env, notes, .git with its config). Not a git checkout: the folder itself."""
    listing = subprocess.run(["git", "-C", str(course_root), "ls-files", "-z"], capture_output=True)
    if listing.returncode != 0:
        return course_root
    for rel in listing.stdout.decode().split("\0"):
        src = course_root / rel
        if rel and src.is_file() and not src.is_symlink():
            (dest / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dest / rel)
    return dest


def _run_python(code: str, args: list[str], course_root: Path, timeout: int, what: str, *,
                entry: Path | None = None, sandbox_image: str | None = None, unsafe_host: bool = False) -> dict:
    """Run ``code`` with ``args`` (then ``entry``'s path, if any, then an output file it writes JSON to) in a clean
    Python: in the sandbox when ``sandbox_image`` is given, else in a subprocess on this machine.

    An entry runs on this machine only with ``unsafe_host``: the refusal is here, where code runs, so no caller can
    skip it. In the sandbox the result comes back on stdout, never through a folder the container could write (a
    symlink there would make this process read any file of yours, or hang on a FIFO), and the entry's own output
    stays out of the report (it can print anything it can read)."""
    if entry is not None and not sandbox_image and not unsafe_host:
        raise RuntimeError(REFUSAL)
    with tempfile.TemporaryDirectory(prefix="validate-challenge-") as tmp:
        out_file = Path(tmp) / "out.json"
        try:
            if sandbox_image:
                job = Path(tmp) / "job"
                job.mkdir()
                (job / "run.py").write_text(code + textwrap.dedent(f"""
                    import sys as _sys
                    _sys.__stdout__.write("\\n{_RESULT_MARKER}" + open(_sys.argv[-1], encoding="utf-8").read())
                """), encoding="utf-8")
                if entry is not None:
                    shutil.copyfile(entry, job / "entry.py")      # a fixed name: nothing of the file's name reaches docker
                course = _tracked_copy(course_root, Path(tmp) / "course")
                argv = ["python3", "/job/run.py", *args, *(["/job/entry.py"] if entry else []), "/work/out.json"]
                run = sandbox.run(sandbox_image, argv, timeout=timeout, ro=[(course, "/course"), (job, "/job")],
                                  tmpfs=[("/work", "64m")], output_limit=_RESULT_LIMIT,
                                  env={"PYTHONPATH": "/course", "PYTHONDONTWRITEBYTECODE": "1", "PYTHONNOUSERSITE": "1",
                                       "MPLBACKEND": "Agg"})
                if run.returncode != 0 or _RESULT_MARKER not in run.stdout:
                    if run.stderr.strip():   # for the maintainer at this terminal, not for the report
                        sys.stderr.write(f"[{what}: the sandboxed run's last output]\n{run.stderr[-4000:]}\n")
                    raise RuntimeError(f"{what} failed in the sandbox (exit code {run.returncode})")
                text = run.stdout.rsplit(_RESULT_MARKER, 1)[1]
            else:
                env = {k: v for k, v in os.environ.items() if k not in ("EXERCISES_SOLUTIONS", "PYTHONPATH", "PYTHONSTARTUP")}
                env.update(PYTHONPATH=str(course_root), PYTHONDONTWRITEBYTECODE="1", PYTHONNOUSERSITE="1",
                           MPLBACKEND="Agg", MPLCONFIGDIR=tempfile.gettempdir())
                cmd = [sys.executable, "-c", code, *args, *([str(entry.resolve())] if entry else []), str(out_file)]
                run = subprocess.run(cmd, cwd=tmp, env=env, capture_output=True, text=True, timeout=timeout)
                if run.returncode != 0 or not out_file.exists():
                    detail = (run.stderr or run.stdout or f"exit code {run.returncode}").strip()
                    raise RuntimeError(f"{what} failed: {detail.splitlines()[-1] if detail else 'unknown error'}")
                text = out_file.read_text(encoding="utf-8")
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError(f"{what} timed out after {timeout} s") from exc
        try:
            return json.loads(text)
        except ValueError as exc:
            raise RuntimeError(f"{what} returned something that isn't JSON") from exc


def _score_in_subprocess(
    seeds: list[int],
    entry_path: Path | None = None,
    course_root: Path = ROOT,
    timeout: int = 120,
    sandbox_image: str | None = None,
    unsafe_host: bool = False,
) -> dict:
    """Re-score par (in a subprocess with no entry) and the entry (#94): its plans and trajectories come back from a
    subprocess as plain data, and are verified and scored here, where the entry's code never ran."""
    # Par runs where the entry runs, so both are measured on the same system (check counts can differ by OS).
    par = _run_python(_PAR_RUNNER, [json.dumps(seeds)], course_root, timeout, "re-scoring par",
                      sandbox_image=sandbox_image)
    entry = None
    if entry_path is not None:
        runs = _run_python(_ENTRY_RUNNER, [json.dumps(seeds)], course_root, timeout, "re-score",
                           entry=entry_path, sandbox_image=sandbox_image, unsafe_host=unsafe_host)
        try:
            entry = challenges.score_runs(runs, tuple(seeds))
        except (KeyError, TypeError, ValueError, IndexError) as exc:   # the entry's process sent back the wrong shape
            raise RuntimeError(f"re-score returned malformed data ({type(exc).__name__})") from exc
    return {"par": par, "entry": entry, "scored_system": "Linux" if sandbox_image else platform.system()}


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
    sandbox_image: str | None = None,
    unsafe_host: bool = False,
    scoring_seeds: list[int] | None = None,
) -> tuple[list[str], list[str], dict]:
    """Deterministically re-score par (and entry, if given) on data['scene_seeds'], and check the submitted scores.

    With ``scoring_seeds`` (a month's revealed seeds), score on those instead: the submitted scores came from other
    seeds, so they are not compared, and an entry that fails a scoring seed is disqualified there, not an error."""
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

    flags = entry_flags(entry_path.read_text(encoding="utf-8", errors="replace")) if entry_path is not None else []
    if flags:
        warnings.append("fewest-checks can't be trusted without a maintainer reading the entry, which touches the "
                        "scorer or the collision checker: " + "; ".join(flags[:5]) + (" ..." if len(flags) > 5 else ""))
    try:
        scored = _score_in_subprocess(scoring_seeds or data["scene_seeds"], entry_path=entry_path,
                                      course_root=course_root, timeout=timeout, sandbox_image=sandbox_image,
                                      unsafe_host=unsafe_host)
    except RuntimeError as exc:
        return [str(exc)], warnings, {}
    if scoring_seeds is not None:
        verified_challenges = {}
        for name, (unit, _decimals) in CHALLENGE_SPECS.items():
            par_res = scored["par"][name]
            if par_res["problem"] is not None:
                errors.append(f"reference entry invalid for {name!r}: {par_res['problem']}")
            verified_challenges[name] = {**scored["entry"][name], "unit": unit, "par": par_res["score"]}
        return errors, warnings, {"scored_system": scored["scored_system"], "challenges": verified_challenges,
                                  "checks_rankable": not flags, "check_flags": flags}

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

    return errors, warnings, {"scored_system": scored_os, "challenges": verified_challenges,
                              "checks_rankable": entry_path is not None and not flags, "check_flags": flags}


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
    sandbox_image: str | None = None,
    unsafe_host: bool = False,
    scoring_seeds: list[int] | None = None,
    salt: str | None = None,
    commitment: str | None = None,
) -> dict:
    """Validate pasted challenge JSON text and return a PII-free report dict.

    With ``scoring_seeds``, ``salt`` and ``commitment`` (a month's close), check the seeds against the commitment,
    then score the entry on them: see the module docstring.

    Re-scoring an entry runs its code: in the sandbox (``sandbox_image``), or on this machine only with
    ``unsafe_host``. With neither, the report is invalid and says so; nothing of the entry runs."""
    errors = validate_handle(handle)
    if scoring_seeds is not None:
        errors += check_scoring_seeds(scoring_seeds, salt, commitment)
        if entry_path is None:
            errors.append("scoring on the month's seeds needs the entry (--entry)")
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
                allow_public_seed=allow_public_seed or scoring_seeds is not None,   # practice may use seed 0
                allow_disqualified=allow_disqualified or scoring_seeds is not None,
            )
        )

    rescore_info: dict = {}
    if not errors and not schema_only and entry_path is not None and not sandbox_image and not unsafe_host:
        errors.append(REFUSAL)
    if not errors and not schema_only:
        r_errors, r_warnings, rescore_info = rescore_submission(
            data,
            entry_path=entry_path,
            course_root=course_root,
            timeout=timeout,
            allow_disqualified=allow_disqualified,
            cross_os_check_tolerance=cross_os_check_tolerance,
            sandbox_image=sandbox_image,
            unsafe_host=unsafe_host,
            scoring_seeds=scoring_seeds,
        )
        errors.extend(r_errors)
        warnings.extend(r_warnings)

    entry_verified = bool(entry_path is not None and not errors and not schema_only)
    checks_rankable = bool(rescore_info.get("checks_rankable")) and not errors
    challenges_out = rescore_info.get("challenges") or (data.get("challenges") if isinstance(data, dict) else None)
    held = {}
    if challenges_out:
        # A score is verified only if this machine re-scored the entry itself; fewest-checks also needs an entry
        # whose source can't have faked its count (#94). A held score must never be ranked unread.
        challenges_out = {name: {**item, "verified": entry_verified and item.get("problem") is None
                                 and (name != "fewest-checks" or checks_rankable)}
                          for name, item in challenges_out.items()}
        if entry_verified and not checks_rankable:
            flags = rescore_info.get("check_flags") or []
            held["fewest-checks"] = ("the entry touches the scorer or the collision checker: " + "; ".join(flags[:5])
                                     + (" ..." if len(flags) > 5 else ""))
    return {
        "valid": not errors,
        "errors": errors,
        "warnings": warnings,
        "handle": handle,
        "format": data.get("format") if isinstance(data, dict) else None,
        "course_version": data.get("course_version") if isinstance(data, dict) else None,
        # The seeds the scores are on: the month's revealed seeds, or else the submission's own.
        "scene_seeds": scoring_seeds or (data.get("scene_seeds") if isinstance(data, dict) else None),
        "submitted_seeds": data.get("scene_seeds") if isinstance(data, dict) else None,
        "seed_commitment": commitment.lower() if scoring_seeds is not None and commitment else None,
        "entry_sha256": data.get("entry_sha256") if isinstance(data, dict) else None,
        "entry_verified": entry_verified,
        # Paths and trajectories are verified outside the entry's process; its check count can't be (#94).
        "checks_rankable": checks_rankable,
        "held": held,                                  # {challenge: why}: for a maintainer to read, not to rank
        "submitted_system": data.get("environment", {}).get("system") if isinstance(data, dict) else None,
        "scored_system": rescore_info.get("scored_system"),
        "challenges": challenges_out,
    }


def _format_report(report: dict) -> str:
    if not report["valid"]:
        lines = ["INVALID challenge submission:"]
        lines.extend(f"  - {err}" for err in report["errors"])
        return "\n".join(lines)
    mode = "entry + par re-scored" if report["entry_verified"] else "schema + par re-scored"
    if report.get("seed_commitment"):
        mode = f"entry + par scored on the month's seeds, commitment {report['seed_commitment'][:12]}"
    who = f"@{report['handle']} " if report["handle"] else ""
    held = report.get("held") or {}
    verdict = "VALID"
    out = [name for name, item in (report["challenges"] or {}).items() if item.get("problem")]
    if held or out:                                    # never print a bare VALID next to a number nobody verified
        ok = [name for name in (report["challenges"] or {}) if name not in held and name not in out]
        verdict = (f"VALID: {', '.join(ok) or 'nothing'}. "
                   + "".join(f"{name}: HELD for a maintainer to read ({why}). " for name, why in held.items())
                   + "".join(f"{name}: disqualified. " for name in out) + "\n ")
    lines = [
        f"{verdict} {who}({mode}; seeds={report['scene_seeds']}, version={report['course_version']}, "
        f"sha256={report['entry_sha256'][:12]}):"
    ]
    for w in report["warnings"]:
        lines.append(f"  ! {w}")
    for name, item in (report["challenges"] or {}).items():
        score_str = "invalid" if item["problem"] else str(item["score"])
        if name in held:
            lines.append(f"  - {name:20s} HELD: {score_str} {item['unit']} unverified, not to be ranked (par {item['par']})")
        else:
            lines.append(f"  - {name:20s} {score_str} {item['unit']} (par {item['par']})")
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("submission", nargs="?",
                        help="path to JSON or Discussion Markdown file, or '-' for stdin")
    parser.add_argument("--new-seeds", action="store_true",
                        help="print a month's scoring seeds, salt and commitment: publish only the commitment")
    parser.add_argument("--scoring-seeds", type=int, nargs="+", metavar="SEED",
                        help="score the entry on the month's revealed seeds (needs --salt and --commitment)")
    parser.add_argument("--salt", help="the salt revealed with the scoring seeds")
    parser.add_argument("--commitment", help="the SHA-256 published when the month's thread opened")
    parser.add_argument("--entry", type=Path, help="learner's my_challenges.py for sha256 + full deterministic re-score")
    parser.add_argument("--seeds", type=int, nargs="+", metavar="SEED", help="require these exact scene_seeds")
    parser.add_argument("--course-version", help="require this exact course_version")
    parser.add_argument("--handle", help="optional GitHub handle to include in the validated record")
    parser.add_argument("--allow-public-seed", action="store_true", help="allow scene seed 0 (practice only)")
    parser.add_argument("--allow-disqualified", action="store_true", help="allow entries with a challenge problem")
    parser.add_argument("--schema-only", action="store_true", help="validate schema and version only (skip re-scoring)")
    parser.add_argument("--timeout", type=int, default=120, help="subprocess timeout in seconds (default: %(default)s)")
    parser.add_argument("--json", action="store_true", help="print the validated result as JSON")
    parser.add_argument("--sandbox-image", default=os.environ.get(sandbox.ENV_VAR),
                        help=f"Docker image to run the entry in (default: ${sandbox.ENV_VAR}); see tools/sandbox.py")
    parser.add_argument("--unsafe-host", action="store_true",
                        help="run the entry's code on this machine, without the sandbox: only for code you trust")
    args = parser.parse_args(argv)
    if args.new_seeds:
        print(json.dumps(new_scoring_seeds(), indent=2))
        return 0
    if args.submission is None:
        parser.error("a submission is required (or --new-seeds)")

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
        sandbox_image=args.sandbox_image,
        unsafe_host=args.unsafe_host,
        scoring_seeds=args.scoring_seeds,
        salt=args.salt,
        commitment=args.commitment,
    )
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        print(_format_report(report))
    return 0 if report["valid"] else 1


if __name__ == "__main__":
    sys.exit(main())
