"""Challenges: open-ended problems with a score. Edit exercises/my_challenges.py, then run

    python -m exercises challenge                  # the scoreboard
    python -m exercises challenge --json           # the same result as JSON, to paste into a Discussion
    python -m exercises challenge --scene-seed 0   # practise on the public demo 00 scene only

    fewest-checks       Plan the UR5 around three obstacles with as few collision checks as possible.
    shortest-path       Same run, scored by joint-space path length.
    fastest-trajectory  Time a 6-joint path as fast as possible within velocity and acceleration
                        limits, without straying more than 0.01 rad from it.
    gentlest-trajectory Follow the same path in at most 3.0 s with the lowest peak joint acceleration.

How a score is made, so it means the same thing on every machine:
- Every entry runs on 3 scene variants (seeds 1, 2, 3 by default). A variant moves the goal and nudges the
  obstacles (seed 0 is the public demo 00 scene). The score is the median, and an entry that fails any
  variant is invalid. Any other seeds work too (--scene-seed), and an entry tuned to the default seeds may not
  hold up on new ones.
- Scores measure collision checks (every call into the course's collision checker during your entry),
  path length in rad, trajectory duration in s and peak acceleration in rad/s^2. Wall-clock time is irrelevant.
- NumPy's global random generator and Python's `random` are seeded with the scene seed before each run, so an
  entry that uses them (or seeds its own) scores the same every time. The course's shortcutting draws from the
  global one too, unless an entry passes it an ``rng`` of its own (core.path_smoothing).
- Every returned edge is re-checked every 0.02 rad, and every trajectory against the limits. Those checks
  are the scorer's own and are not counted.
- Paths and trajectories are re-checked by the scorer, but the check count can only be measured inside the entry:
  an entry that does more with the checker or the scorer than call them has no fair fewest-checks score, and only
  its code shows that (#94).
- On Linux the scores are bit-for-bit identical across machines (arm64 and x86-64 measured). On macOS, Accelerate's
  BLAS rounds forward kinematics' last bits differently, so a planning entry can differ by a few checks. The
  --json result records the system it ran on.
"""

import hashlib
import json
import platform
import random
import statistics
from contextlib import contextmanager
from importlib import metadata

import numpy as np

from core import collision_manager
from core.collision_manager import Box, ShapeCollisionManager, Sphere
from core.robot_model import UR5RobotModel, dot, euclidean_distance
from core.state_space import JointStateSpace

RESULT_FORMAT = "arm-planning-is-not-magic/challenge-result/1"
PUBLIC_SEED = 0
DEFAULT_SEEDS = (1, 2, 3)

# --- Scene for the planning challenges: seed 0 is demos/00_start_here.py's scene ----------

Q_START = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
Q_GOAL = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
OBSTACLES = [
    Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])),
    Box(np.array([0.15, 0.38, 0.38]), np.array([0.06, 0.08, 0.55])),
    Sphere(np.array([0.3, 0.3, 0.42]), 0.07),
]
VERIFY_STEP = 0.02  # rad: every returned edge is re-checked this finely (uncounted)

# --- Path and limits for the timing challenge ---------------------------------------------

# Twelve samples of a smooth curve, like smooth_path's output: stopping at each one is a waste.
_S = np.linspace(0.0, 1.0, 12)
_TIMING_AMPLITUDES = np.array([1.6, 0.4, 1.0, -0.6, 0.2, 0.2])


def _timing_curve(amplitudes):
    a = amplitudes
    return np.column_stack([a[0] * _S, a[1] * np.sin(np.pi * _S), a[2] * _S**2, a[3] * _S,
                            a[4] * np.sin(2 * np.pi * _S), a[5] * _S])


TIMING_PATH = _timing_curve(_TIMING_AMPLITUDES)
V_MAX = np.full(6, 1.0)  # rad/s
A_MAX = np.full(6, 2.0)  # rad/s^2
DEADLINE = 3.0          # s for gentlest-trajectory
MAX_DEVIATION = 0.012    # rad from the path (0.01 + a little sampling slack)
LIMIT_SLACK = 1.05       # finite differences of sampled motion are noisy: allow 5%




# --- Scene variants --------------------------------------------------------------------------


def _blocked(robot, a, b):
    """Does the straight joint-space move a -> b hit something? (Then the variant needs a planner.)"""
    n = max(1, int(np.ceil(euclidean_distance(a, b) / VERIFY_STEP)))
    return any(robot.in_collision(a + (b - a) * k / n) for k in range(n + 1))


def scene(seed=PUBLIC_SEED):
    """``(q_start, q_goal, obstacles)`` for a scene seed.

    Seed 0 is the public scene. Any other seed moves the goal (base, shoulder and elbow angles) and nudges every
    obstacle by up to 3 cm. It keeps the start and goal free and the straight move blocked. NumPy's ``default_rng``
    gives the same numbers on every machine, so a seed names the same scene everywhere.
    """
    if seed == PUBLIC_SEED:
        return Q_START.copy(), Q_GOAL.copy(), list(OBSTACLES)
    rng = np.random.default_rng(seed)
    robot = UR5RobotModel()
    while True:
        goal = Q_GOAL + np.array([rng.uniform(-0.4, 0.4), rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), 0, 0, 0])
        obstacles = [Box(o.center + rng.uniform(-0.03, 0.03, 3), o.size) if isinstance(o, Box)
                     else Sphere(o.center + rng.uniform(-0.03, 0.03, 3), o.radius) for o in OBSTACLES]
        robot.set_collision_manager(ShapeCollisionManager(robot, obstacles))
        if not robot.in_collision(Q_START) and not robot.in_collision(goal) and _blocked(robot, Q_START, goal):
            return Q_START.copy(), goal, obstacles


def timing_path(seed=PUBLIC_SEED):
    """The timing challenge's path for a seed: seed 0 is the public curve, others scale each joint by 0.8-1.2."""
    if seed == PUBLIC_SEED:
        return TIMING_PATH.copy()
    return _timing_curve(_TIMING_AMPLITUDES * np.random.default_rng(seed).uniform(0.8, 1.2, 6))


def planning_scene(seed=PUBLIC_SEED):
    q_start, q_goal, obstacles = scene(seed)
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, obstacles))
    return robot, JointStateSpace(robot), q_start, q_goal


# --- Running an entry ----------------------------------------------------------------------


@contextmanager
def counting_collision_checks():
    """Count every call into the course's collision checker while the block runs, by any route:
    ``state_space.is_valid``, ``robot.in_collision``, a checker the entry builds itself, or a reference to
    ``ShapeCollisionManager.in_collision`` taken earlier: the method counts its own calls (#95). The count is ready
    when the block ends."""
    count = [0]
    start = collision_manager.CHECKS[0]
    try:
        yield count
    finally:
        count[0] = collision_manager.CHECKS[0] - start


def seed_global_rngs(seed):
    np.random.seed(seed)
    random.seed(seed)


def run_planner(plan, seed=PUBLIC_SEED):
    """Run ``plan(state_space, q_start, q_goal)`` on one scene and keep only what it returned:
    ``{"path": [[6 floats], ...] or None, "checks": n}``. Nothing here is a verdict: ``verify_planner`` decides."""
    robot, space, q_start, q_goal = planning_scene(seed)
    seed_global_rngs(seed)
    with counting_collision_checks() as count:
        path = plan(space, q_start.copy(), q_goal.copy())
    return {"path": None if path is None else [np.asarray(q, dtype=float).tolist() for q in path], "checks": count[0]}


def verify_planner(raw, seed=PUBLIC_SEED):
    """Judge a ``run_planner`` result on its own, with a fresh scene: ``{"problem", "checks", "length"}``.

    It needs nothing from the run but the returned path and the check count, so it could run in a process the entry
    never touched (#94)."""
    robot, space, q_start, q_goal = planning_scene(seed)
    result = {"problem": None, "checks": int(raw["checks"]), "length": None}
    path = raw["path"]
    if path is None or len(path) < 2:
        return {**result, "problem": "no path returned"}
    try:
        path = [np.asarray(q, dtype=float) for q in path]
    except (TypeError, ValueError):
        return {**result, "problem": "every configuration must be 6 finite joint angles"}
    if any(q.shape != (6,) or not np.all(np.isfinite(q)) for q in path):
        return {**result, "problem": "every configuration must be 6 finite joint angles"}
    if not (np.allclose(path[0], q_start) and np.allclose(path[-1], q_goal)):
        return {**result, "problem": "path must start at q_start and end at q_goal"}
    for a, b in zip(path, path[1:]):
        steps = max(1, int(np.ceil(euclidean_distance(a, b) / VERIFY_STEP)))
        for s in np.linspace(0.0, 1.0, steps + 1):
            q = a + s * (b - a)
            if not space.within_limits(q) or robot.in_collision(q):
                return {**result, "problem": f"edge passes through an obstacle or a joint limit near {np.round(q, 2)}"}
    return {**result, "length": float(sum(euclidean_distance(a, b) for a, b in zip(path, path[1:])))}


def score_planner(plan, seed=PUBLIC_SEED):
    """Run ``plan(state_space, q_start, q_goal)`` on one scene. Returns ``{"problem", "checks", "length"}``."""
    return verify_planner(run_planner(plan, seed), seed)


def _distance_to_path(q, path):
    best = np.inf
    for a, b in zip(path, path[1:]):
        u = np.clip(dot(q - a, b - a) / dot(b - a, b - a), 0.0, 1.0)
        best = min(best, euclidean_distance(q, a + u * (b - a)))
    return best


def run_timing(time_path, seed=PUBLIC_SEED):
    """Run ``time_path(path, v_max, a_max) -> (t, q)`` on one path and keep only what it returned:
    ``{"t": [...], "q": [[...], ...]}``. ``verify_timing`` decides."""
    path = timing_path(seed)
    seed_global_rngs(seed)
    t, q = time_path(path.copy(), V_MAX.copy(), A_MAX.copy())
    return {"t": np.asarray(t, dtype=float).tolist(), "q": np.asarray(q, dtype=float).tolist()}


def run_gentle(gentle_time_path, seed=PUBLIC_SEED):
    """Run the entry with the same path and limits as fastest-trajectory, plus the deadline."""
    return run_timing(lambda path, v_max, a_max: gentle_time_path(path, v_max, a_max, DEADLINE), seed)


def _check_trajectory(raw, seed):
    """Return (problem, duration, peak acceleration) from the samples alone for both timing challenges."""
    path = timing_path(seed)
    t, q = np.asarray(raw["t"], dtype=float), np.asarray(raw["q"], dtype=float)

    def bad(problem):
        return problem, None, None

    if t.ndim != 1 or q.ndim != 2 or q.shape[1] != 6 or len(t) != len(q) or len(t) < 3:
        return bad("return (t, q) with t of shape (N,) and q of shape (N, 6)")
    # Every check below compares numbers, and a comparison with NaN is always false (#98).
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(q))):
        return bad("time stamps and positions must be finite numbers")
    if t[0] != 0.0:
        return bad("the trajectory must start at t = 0 (its duration is the last time stamp)")
    if np.any(np.diff(t) <= 0):
        return bad("time stamps must strictly increase")
    if not (np.allclose(q[0], path[0]) and np.allclose(q[-1], path[-1])):
        return bad("trajectory must start and end at the path's ends")
    worst = max(_distance_to_path(p, path) for p in q)
    if worst > MAX_DEVIATION:
        return bad(f"strays {worst:.3f} rad from the path (max {MAX_DEVIATION})")
    dt = np.diff(t)
    velocity = np.diff(q, axis=0) / dt[:, None]
    acceleration = np.diff(velocity, axis=0) / ((dt[:-1] + dt[1:]) / 2)[:, None]
    if np.any(np.abs(velocity) > V_MAX * LIMIT_SLACK):
        return bad(f"velocity reaches {np.abs(velocity).max():.2f} rad/s (limit {V_MAX[0]})")
    if np.any(np.abs(acceleration) > A_MAX * LIMIT_SLACK):
        return bad(f"acceleration reaches {np.abs(acceleration).max():.2f} rad/s^2 (limit {A_MAX[0]})")
    return None, float(t[-1]), float(np.abs(acceleration).max())


def verify_timing(raw, seed=PUBLIC_SEED):
    """Judge a ``run_timing`` result on its own: ``{"problem", "duration"}`` (see ``verify_planner``)."""
    problem, duration, _ = _check_trajectory(raw, seed)
    return {"problem": problem, "duration": duration}


def verify_gentle(raw, seed=PUBLIC_SEED):
    """Measure the peak absolute acceleration across all joints and time steps for an on-time trajectory."""
    problem, duration, peak = _check_trajectory(raw, seed)
    if problem is None and duration > DEADLINE:
        return {"problem": f"trajectory exceeds the {DEADLINE} s deadline", "peak_acceleration": None}
    return {"problem": problem, "peak_acceleration": peak}


def score_timing(time_path, seed=PUBLIC_SEED):
    """Run ``time_path(path, v_max, a_max) -> (t, q)`` on one path. Returns ``{"problem", "duration"}``."""
    return verify_timing(run_timing(time_path, seed), seed)


# --- The result ----------------------------------------------------------------------------

CHALLENGES = (  # name, scoreboard label, unit, which scorer, which value, decimals in the result
    ("fewest-checks", "collision checks", "collision checks", "plan", "checks", 0),
    ("shortest-path", "path length [rad]", "rad", "plan", "length", 4),
    ("fastest-trajectory", "duration [s]", "s", "time", "duration", 4),
    ("gentlest-trajectory", "peak accel [rad/s^2]", "rad/s^2", "gentle", "peak_acceleration", 4),
)


def score(entries, seeds=DEFAULT_SEEDS):
    """Score a module's planner and both timing entries on every seed. Returns ``{challenge: result}``, where a result
    is ``{"score", "per_seed", "problem"}``: the median over seeds, or ``None`` and the first problem found."""
    return score_runs(run_entry(entries, seeds), seeds)


def run_entry(entries, seeds=DEFAULT_SEEDS):
    """Collect the planner and both timings on each seed, unjudged, as plain lists for JSON."""
    return {"plan": [run_planner(entries.plan, s) for s in seeds],
            "time": [run_timing(entries.time_path, s) for s in seeds],
            "gentle": [run_gentle(entries.gentle_time_path, s) for s in seeds]}


def score_runs(runs, seeds=DEFAULT_SEEDS):
    """Judge ``run_entry``'s output: every path and trajectory is re-verified here, so the result depends only on
    what the entry returned, not on anything it did to this process (#94)."""
    runs = {"plan": [verify_planner(r, s) for r, s in zip(runs["plan"], seeds)],
            "time": [verify_timing(r, s) for r, s in zip(runs["time"], seeds)],
            "gentle": [verify_gentle(r, s) for r, s in zip(runs["gentle"], seeds)]}
    return median_results(CHALLENGES, runs, seeds)


def median_results(table, runs, seeds):
    """``{challenge: {"score", "per_seed", "problem"}}`` for each row of ``table``, from ``runs[scorer]`` (one result
    dict per seed): the median over seeds, or ``None`` and the first problem found."""
    results = {}
    for name, _label, _unit, scorer, key, decimals in table:
        problem = next((f"seed {s}: {r['problem']}" for s, r in zip(seeds, runs[scorer]) if r["problem"]), None)
        per_seed = [None if problem else round(r[key], decimals) if decimals else int(r[key]) for r in runs[scorer]]
        median = None if problem else statistics.median(per_seed)
        if median is not None:
            median = round(median, decimals) if decimals else int(round(median))
        results[name] = {"score": median, "per_seed": per_seed, "problem": problem}
    return results


def result_json(yours, par, seeds, entry_path, table=CHALLENGES):
    """The stable, machine-independent result a learner can paste into a Discussion (sorted keys, no timings)."""
    try:
        version = metadata.version("arm-planning-is-not-magic")
    except metadata.PackageNotFoundError:
        version = "unknown"
    with open(entry_path, "rb") as f:
        entry_sha = hashlib.sha256(f.read()).hexdigest()
    units = {name: unit for name, _label, unit, *_ in table}
    payload = {
        "format": RESULT_FORMAT,
        "course_version": version,
        "entry_sha256": entry_sha,
        "scene_seeds": list(seeds),
        "challenges": {name: {**yours[name], "unit": units[name], "par": par[name]["score"]} for name in units},
        "environment": {"python": platform.python_version(), "numpy": np.__version__,
                        "machine": platform.machine(), "system": platform.system()},
    }
    return json.dumps(payload, indent=2, sort_keys=True)
