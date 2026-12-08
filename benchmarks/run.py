#!/usr/bin/env python3
"""
Lightweight, readable benchmark suite for the hot paths learners run.

Measures median and p95 latency (ms) across:
  - URDF forward kinematics (`UR5RobotModel.fk`) and 9-point skeleton (`link_positions`)
  - Exact closed-form UR5 IK (`URKinematics.inverse_kinematics`)
  - `ShapeCollisionManager.in_collision` on the demo-00 scene (free + colliding, self + floor)
  - `ScratchPlanner` vs `OMPLPlanner` (`RRT-Connect` on demo-00; OMPL seeds once per process), each with its
    default settings (scratch: a 2.5 rad step, edges every 0.1 rad; OMPL: its own range, edges every 0.05 rad).
    A latency regression check of this code, not a ranking of the two: the settings differ.
  - `smooth_path` (150 shortcut iterations + spline + collision validation)
  - `ToppraTimeParameterizer` (`mode="smooth"`)

Usage:
    python benchmarks/run.py                                      # run & print table
    python benchmarks/run.py --out benchmarks/results/baseline.json
    python benchmarks/run.py --compare benchmarks/results/baseline.json
"""

import argparse
import json
import os
import platform
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from core.collision_manager import Box, ShapeCollisionManager, Sphere  # noqa: E402
from core.kinematics.ur_kinematics import URKinematics  # noqa: E402
from core.path_smoothing import smooth_path  # noqa: E402
from core.robot_model import UR5RobotModel  # noqa: E402
from core.state_space import JointStateSpace  # noqa: E402
from parameterization.toppra_parameterization import ToppraTimeParameterizer  # noqa: E402
from planners import OMPL_AVAILABLE, ScratchPlanner  # noqa: E402

if OMPL_AVAILABLE:
    from ompl import util as ou  # type: ignore

    from planners import OMPLPlanner  # noqa: E402

    ou.setLogLevel(ou.LOG_WARN)

DEFAULT_RESULTS_DIR = ROOT / "benchmarks" / "results"
DEFAULT_THRESHOLD = 0.25

UR5_VEL_LIMITS = np.array([2.0, 2.0, 2.0, 2.0, 2.0, 2.0], dtype=float)
UR5_ACC_LIMITS = np.array([1.5, 1.5, 1.5, 1.5, 1.5, 1.5], dtype=float)
Q_START = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0], dtype=float)
Q_GOAL = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0], dtype=float)
Q_HIT = 0.5 * (Q_START + Q_GOAL)  # passes directly through the demo-00 diagonal slab


def _build_demo00_scene():
    """Return (robot, collision_manager, state_space) matching the demo-00 3-obstacle scene."""
    robot = UR5RobotModel(collision_manager=None)
    shapes = [
        Box(np.array([0.24, 0.27, 0.4]), np.array([0.4, 0.06, 0.3])),
        Box(np.array([0.15, 0.38, 0.38]), np.array([0.06, 0.08, 0.55])),
        Sphere(np.array([0.3, 0.3, 0.42]), 0.07),
    ]
    cm = ShapeCollisionManager(robot, shapes=shapes, self_collision=True, floor_z=0.0)
    robot.set_collision_manager(cm)
    return robot, cm, JointStateSpace(robot)


def _measure(fn: Callable[[int], Any], runs: int, batch: int = 1) -> Dict[str, Any]:
    """Warm up twice, then collect `runs` timing samples of `batch` calls each."""
    fn(0)
    fn(-1)
    samples_ms: List[float] = []
    for run_idx in range(runs):
        t0 = time.perf_counter()
        for b in range(batch):
            fn(run_idx * batch + b + 1)
        elapsed_ms = ((time.perf_counter() - t0) * 1000.0) / batch
        samples_ms.append(elapsed_ms)

    arr = np.asarray(samples_ms, dtype=float)
    return {
        "median_ms": float(np.median(arr)),
        "p95_ms": float(np.percentile(arr, 95)),
        "min_ms": float(np.min(arr)),
        "max_ms": float(np.max(arr)),
        "runs": int(runs),
        "batch": int(batch),
    }


def _git_info() -> Dict[str, Any]:
    def _git(args: List[str]) -> str:
        try:
            out = subprocess.check_output(["git", *args], cwd=ROOT, stderr=subprocess.DEVNULL)
            return out.decode("utf-8").strip()
        except Exception:
            return "unknown"

    return {
        "commit": _git(["rev-parse", "--short", "HEAD"]),
        "branch": _git(["rev-parse", "--abbrev-ref", "HEAD"]),
        "dirty": bool(_git(["status", "--porcelain"])),
    }


def _machine_info() -> Dict[str, Any]:
    return {
        "python": platform.python_version(),
        "platform": platform.platform(),
        "machine": platform.machine(),
        "processor": platform.processor() or "unknown",
        "cpu_count": os.cpu_count(),
        "numpy": np.__version__,
    }


def run_suite(runs: int = 15, only: Optional[set] = None) -> Dict[str, Any]:
    """Execute the hot-path benchmarks and return a structured JSON-serializable report."""
    robot, cm, space = _build_demo00_scene()
    ur_ik = URKinematics(robot.kinematics)
    target_pose = robot.fk(Q_START)

    assert not cm.in_collision(Q_START), "Expected demo-00 Q_START to be collision-free"
    assert cm.in_collision(Q_HIT), "Expected demo-00 midpoint Q_HIT to be in collision"

    raw_path = ScratchPlanner(space, "RRT-Connect", seed=1).plan(Q_START, Q_GOAL, timeout=5.0)
    assert raw_path is not None, "ScratchPlanner failed to solve demo-00 scene"

    smoothed_path = smooth_path(
        raw_path,
        collision_check=robot.in_collision,
        shortcut_iterations=150,
        joint_limits=robot.joint_limits(),
        rng=np.random.RandomState(42),
    )
    parameterizer = ToppraTimeParameterizer(
        v_max=UR5_VEL_LIMITS, a_max=UR5_ACC_LIMITS, mode="smooth"
    )

    def _run_ompl(call_idx: int):
        # OMPL's RNG.setSeed() only applies once per process before the first solve;
        # call_idx == 0 (warmup) locks the process-wide seed=1, later calls omit seed
        # to avoid repeated warnings while continuing the same deterministic stream.
        seed = 1 if call_idx == 0 else None
        path = OMPLPlanner(space, "RRT-Connect", seed=seed).plan(Q_START, Q_GOAL, timeout=5.0)
        assert path is not None, "OMPLPlanner failed to solve demo-00 scene"
        return path

    def _run_smooth(_call_idx: int):
        return smooth_path(
            raw_path,
            collision_check=robot.in_collision,
            shortcut_iterations=150,
            joint_limits=robot.joint_limits(),
            rng=np.random.RandomState(42),
        )

    specs: List[tuple[str, int, Callable[[int], Any], Optional[str]]] = [
        ("urdf_fk", 200, lambda _: robot.fk(Q_START), "UR5RobotModel.fk(q)"),
        ("urdf_link_positions", 200, lambda _: robot.link_positions(Q_START), "9 skeleton points"),
        ("exact_ur_ik", 100, lambda _: ur_ik.inverse_kinematics(target_pose), "8 closed-form branches"),
        (
            "collision_demo00_free",
            100,
            lambda _: cm.in_collision(Q_START),
            "3 shapes + floor + self (free)",
        ),
        (
            "collision_demo00_colliding",
            100,
            lambda _: cm.in_collision(Q_HIT),
            "3 shapes + floor + self (hit)",
        ),
        (
            "scratch_rrt_connect",
            1,
            lambda _: ScratchPlanner(space, "RRT-Connect", seed=1).plan(
                Q_START, Q_GOAL, timeout=5.0
            ),
            "seeded RRT-Connect on demo-00",
        ),
    ]
    if OMPL_AVAILABLE:
        specs.append(
            (
                "ompl_rrt_connect",
                1,
                _run_ompl,
                "OMPL RRT-Connect (seeds once per process on first call)",
            )
        )
    specs.extend(
        [
            ("smooth_path", 1, _run_smooth, "150 shortcut iters + spline + re-check"),
            (
                "toppra_smooth",
                1,
                lambda _: parameterizer.compute(smoothed_path),
                "ToppraTimeParameterizer(mode='smooth')",
            ),
        ]
    )

    results: Dict[str, Any] = {}
    for name, batch, fn, note in specs:
        if only and name not in only:
            continue
        metrics = _measure(fn, runs=runs, batch=batch)
        if note:
            metrics["note"] = note
        results[name] = metrics

    return {
        "schema_version": 1,
        "timestamp": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "git": _git_info(),
        "machine": _machine_info(),
        "ompl_available": OMPL_AVAILABLE,
        "runs": runs,
        "benchmarks": results,
    }


def compare_reports(
    baseline: Dict[str, Any], current: Dict[str, Any], threshold: float = DEFAULT_THRESHOLD
) -> tuple[List[Dict[str, Any]], bool]:
    """Compare current medians against baseline; return (rows, has_regression)."""
    base_b = baseline.get("benchmarks", {})
    curr_b = current.get("benchmarks", {})
    rows: List[Dict[str, Any]] = []
    has_regression = False
    for name, cur in curr_b.items():
        if name not in base_b:
            rows.append(
                {
                    "name": name,
                    "baseline_ms": None,
                    "current_ms": cur["median_ms"],
                    "delta_pct": None,
                    "status": "NEW",
                }
            )
            continue
        b_ms = float(base_b[name]["median_ms"])
        c_ms = float(cur["median_ms"])
        delta = (c_ms - b_ms) / b_ms if b_ms > 0 else 0.0
        regressed = delta > threshold
        if regressed:
            has_regression = True
        status = (
            f"REGRESSION (>{threshold * 100:.0f}%)"
            if regressed
            else ("FASTER" if delta < -0.10 else "OK")
        )
        rows.append(
            {
                "name": name,
                "baseline_ms": b_ms,
                "current_ms": c_ms,
                "delta_pct": delta * 100.0,
                "status": status,
            }
        )
    return rows, has_regression


def _print_report(report: Dict[str, Any]) -> None:
    m = report["machine"]
    print(f"Machine: {m['machine']} | Python {m['python']} | NumPy {m['numpy']} | runs={report['runs']}")
    print(f"{'Benchmark':<28} {'Median [ms]':>12} {'p95 [ms]':>10} {'Min [ms]':>10} {'Batch':>6}")
    print("-" * 70)
    for name, b in report["benchmarks"].items():
        print(
            f"{name:<28} {b['median_ms']:>12.4f} {b['p95_ms']:>10.4f} "
            f"{b['min_ms']:>10.4f} {b['batch']:>6d}"
        )


def _print_comparison(rows: List[Dict[str, Any]]) -> None:
    print("\nComparison vs baseline:")
    print(f"{'Benchmark':<28} {'Base [ms]':>11} {'Curr [ms]':>11} {'Delta':>9}  Status")
    print("-" * 74)
    for r in rows:
        base_s = f"{r['baseline_ms']:.4f}" if r["baseline_ms"] is not None else "—"
        delta_s = f"{r['delta_pct']:+.1f}%" if r["delta_pct"] is not None else "—"
        print(f"{r['name']:<28} {base_s:>11} {r['current_ms']:>11.4f} {delta_s:>9}  {r['status']}")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=15, help="Timed samples per benchmark (default: 15)")
    parser.add_argument("--out", type=Path, default=None, help="Write JSON report to this path")
    parser.add_argument("--save", action="store_true", help="Save JSON under benchmarks/results/")
    parser.add_argument("--compare", type=Path, default=None, help="Compare against baseline JSON")
    parser.add_argument(
        "--threshold",
        type=float,
        default=DEFAULT_THRESHOLD,
        help="Regression threshold as fraction (default: 0.25 = 25%%)",
    )
    parser.add_argument("--only", type=str, default=None, help="Comma-separated benchmark names")
    args = parser.parse_args(argv)

    only = {s.strip() for s in args.only.split(",") if s.strip()} if args.only else None
    report = run_suite(runs=args.runs, only=only)
    _print_report(report)

    out_path = args.out
    if out_path is None and args.save:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S")
        out_path = DEFAULT_RESULTS_DIR / f"{platform.machine()}-{stamp}.json"
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(f"\nWrote {out_path}")

    if args.compare is not None:
        baseline = json.loads(args.compare.read_text(encoding="utf-8"))
        rows, regressed = compare_reports(baseline, report, threshold=args.threshold)
        _print_comparison(rows)
        if regressed:
            print(f"\nFAIL: regression exceeded {args.threshold * 100:.0f}% threshold.")
            return 1
        print("\nOK: all benchmarks within threshold.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
