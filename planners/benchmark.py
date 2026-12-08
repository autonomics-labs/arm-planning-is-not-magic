"""Shared multi-run benchmarking and comparison reporting for OMPL and scratch planners."""

import time
import warnings
from typing import Any, Callable, Dict, Iterable, Optional

import numpy as np

from planners.scratch import SCRATCH_PLANNERS, ScratchPlanner, compute_path_length


def _make_planner(state_space, name: str, backend: str, step_size: Optional[float], seed: Optional[int]):
    if backend == "scratch":
        return ScratchPlanner(state_space, algorithm=name, step_size=step_size, seed=seed)
    if backend == "ompl":
        from planners.ompl import OMPLPlanner

        return OMPLPlanner(state_space, algorithm=name, step_size=step_size, seed=seed)
    raise ValueError(f"Unknown backend {backend!r}. Expected 'ompl' or 'scratch'.")


def planner_settings(state_space, name: str, backend: str, step_size: Optional[float] = None,
                     max_iters: Optional[int] = None, timeout: Optional[float] = None) -> str:
    """What `name` runs with here, in words: its step (OMPL's "range"), goal bias, iteration budget, RRT*'s
    rewiring rule, PRM's roadmap size, and the edge-check step. A comparison of planners only holds for the settings
    it used, so every table that ranks them prints these too.

    Scratch planners: read from their own defaults (planners/scratch.py). OMPL planners: read back from OMPL after
    OMPLPlanner has configured them, so OMPL's own defaults (its range is 20 % of the space's extent) are reported
    as they are."""
    import inspect

    from planners import scratch

    parts = []
    if backend == "scratch":
        function = scratch.SCRATCH_PLANNERS[name]
        defaults = {k: v.default for k, v in inspect.signature(function).parameters.items()}
        step = scratch._default_step_size(state_space) if step_size is None else float(step_size)
        if name == "PRM":
            parts.append(f"{defaults['n_samples']} samples, {defaults['k_neighbors']} neighbours, "
                         f"edges up to {0.5 * scratch._space_extent(state_space):.2f} rad")
        else:
            parts.append(f"step {step:.2f} rad")
        if "goal_bias" in defaults:
            parts.append(f"goal bias {defaults['goal_bias']:g}")
        if name == "RRT*":
            parts.append(f"rewiring radius {1.3 * step:.2f} rad, refines {defaults['refine_iters']} iterations "
                         "after its first path")
        parts.append(f"at most {max_iters or defaults['max_iters']} iterations")
        edge = inspect.signature(scratch.ScratchPlanner).parameters["edge_step"].default
    else:
        from ompl import base as ob

        from planners.ompl import OMPLPlanner

        wrapper = OMPLPlanner(state_space, name, step_size=step_size)
        si = wrapper._build_space_information()
        pdef = ob.ProblemDefinition(si)
        planner = wrapper._create_planner(si, pdef)
        planner.setProblemDefinition(pdef)
        planner.setup()
        if hasattr(planner, "getRange"):
            parts.append(f"range {planner.getRange():.2f} rad")
        if hasattr(planner, "getGoalBias"):
            parts.append(f"goal bias {planner.getGoalBias():g}")
        if hasattr(planner, "getRewireFactor"):
            rule = "k-nearest" if planner.getKNearest() else "radius"
            parts.append(f"rewiring by {rule}, factor {planner.getRewireFactor():g}")
        if hasattr(planner, "getMaxNearestNeighbors"):
            parts.append(f"{planner.getMaxNearestNeighbors()} neighbours")
        from planners.ompl import _PLANNER_TUNING

        if "objective" in _PLANNER_TUNING.get(name, {}):
            parts.append("keeps shortening the path until its time limit")
        edge = wrapper.edge_step
    parts.append(f"edges checked every {edge:g} rad")
    if timeout is not None:
        parts.append(f"{timeout:g} s time limit")
    return ", ".join(parts)


def benchmark(
    state_space,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    planners: Optional[Iterable[str]] = None,
    n_runs: int = 10,
    timeout: float = 2.0,
    seed: Optional[int] = 1,
    step_size: Optional[float] = 0.1,
    planner_kwargs: Optional[Dict[str, Dict[str, Any]]] = None,
    postprocess: Optional[Callable[[list], list]] = None,
    parameterizer: Optional[Any] = None,
    backend: str = "ompl",
) -> Dict[str, Dict[str, Any]]:
    """
    Benchmark planners across repeated runs.

    With ``backend="scratch"``, every run uses an independent seeded
    ``np.random.Generator`` and is strictly reproducible. With ``backend="ompl"``,
    OMPL's ``ou.RNG.setSeed`` is process-wide and honoured only before the first
    OMPL planner runs in a process, so only ``run_idx == 0`` passes ``seed``.

    Returns per-algorithm summary metrics (success rate, median and IQR of
    planning time and path length) plus a representative path/trajectory for
    visualization.
    """
    if planners is not None:
        names = list(planners)
    elif backend == "scratch":
        names = list(SCRATCH_PLANNERS)
    else:
        from planners.ompl import PLANNERS

        names = list(PLANNERS)

    per_planner_kwargs = planner_kwargs or {}
    results: Dict[str, Dict[str, Any]] = {}

    for name in names:
        extra = per_planner_kwargs.get(name, {})
        run_timeout = float(extra.get("timeout", timeout))
        run_step = extra.get("step_size", step_size)
        runs = []

        for run_idx in range(n_runs):
            if backend == "scratch":
                run_seed = None if seed is None else seed + run_idx
            else:
                # OMPL ignores setSeed() once any OMPL RNG has been initialized.
                from planners.ompl import _OMPL_RNG_LOCKED

                run_seed = seed if (run_idx == 0 and seed is not None and not _OMPL_RNG_LOCKED) else None
            planner = _make_planner(state_space, name, backend, run_step, run_seed)
            t0 = time.perf_counter()
            path = planner.plan(q_start, q_goal, timeout=run_timeout)
            elapsed = time.perf_counter() - t0

            if path is None:
                runs.append({
                    "success": False,
                    "planning_time": elapsed,
                    "path_length": 0.0,
                    "num_waypoints": 0,
                    "path": None,
                    "duration": 0.0,
                    "trajectory": None,
                    "timestamps": None,
                    "error": None,
                })
                continue

            if postprocess is not None:
                path = postprocess(path)

            length = compute_path_length(path)
            timestamps = trajectory = None
            duration = 0.0
            error = None
            if parameterizer is not None:
                try:
                    timestamps, trajectory = parameterizer.compute(path)
                    duration = float(timestamps[-1]) if len(timestamps) > 0 else 0.0
                except Exception as exc:
                    error = f"{type(exc).__name__}: {exc}"
                    warnings.warn(
                        f"Time parameterization failed for planner {name!r}: {error}",
                        RuntimeWarning,
                        stacklevel=2,
                    )
                    timestamps = trajectory = None
                    duration = 0.0

            runs.append({
                "success": True,
                "planning_time": elapsed,
                "path_length": length,
                "num_waypoints": len(path),
                "path": path,
                "duration": duration,
                "trajectory": trajectory,
                "timestamps": timestamps,
                "error": error,
            })

        ok = [r for r in runs if r["success"]]
        n_ok = len(ok)
        if n_ok > 0:
            times = np.array([r["planning_time"] for r in ok])
            lengths = np.array([r["path_length"] for r in ok])
            waypoints = np.array([r["num_waypoints"] for r in ok])
            durations = np.array([r["duration"] for r in ok])
            t_q25, t_med, t_q75 = np.percentile(times, [25, 50, 75])
            l_q25, l_med, l_q75 = np.percentile(lengths, [25, 50, 75])
            d_q25, d_med, d_q75 = np.percentile(durations, [25, 50, 75])
            rep = sorted(ok, key=lambda r: r["planning_time"])[n_ok // 2]
        else:
            t_med = float(np.median([r["planning_time"] for r in runs])) if runs else 0.0
            t_q25 = t_q75 = t_med
            l_med = l_q25 = l_q75 = 0.0
            d_med = d_q25 = d_q75 = 0.0
            waypoints = np.array([0])
            rep = runs[0] if runs else {"path": None, "trajectory": None, "timestamps": None}

        results[name] = {
            "success": n_ok > 0,
            "n_success": n_ok,
            "n_runs": n_runs,
            "success_rate": n_ok / n_runs if n_runs > 0 else 0.0,
            "time_median": float(t_med),
            "time_iqr": float(t_q75 - t_q25),
            "length_median": float(l_med),
            "length_iqr": float(l_q75 - l_q25),
            "waypoints_median": int(np.median(waypoints)),
            "duration_median": float(d_med),
            "duration_iqr": float(d_q75 - d_q25),
            "planning_time": float(t_med),
            "path_length": float(l_med),
            "num_waypoints": int(np.median(waypoints)),
            "trajectory_duration": float(d_med),
            "duration": float(d_med),
            "path": rep["path"],
            "trajectory": rep["trajectory"],
            "timestamps": rep["timestamps"],
            "runs": runs,
            "settings": planner_settings(state_space, name, backend, run_step, extra.get("max_iters"), run_timeout),
        }

    return results


def print_comparison_table(results: Dict[str, Dict[str, Any]], title: str = "PLANNER COMPARISON") -> None:
    """Print benchmark results (single-run or multi-run median +/- IQR) in an ASCII table."""
    print("\n" + "=" * 105)
    print(f"{title} (median +/- IQR)")
    print("=" * 105)

    headers = ["Planner", "Success", "Time med (IQR) s", "Length med (IQR)", "Waypoints", "Duration (s)"]
    col_widths = [20, 10, 22, 22, 11, 14]
    header_row = " | ".join(h.ljust(w) for h, w in zip(headers, col_widths))
    print(header_row)
    print("-" * len(header_row))

    for name, m in results.items():
        succ = f"{m['n_success']}/{m['n_runs']}"
        if m["n_success"] > 0:
            time_str = f"{m['time_median']:.4f} ({m['time_iqr']:.4f})"
            len_str = f"{m['length_median']:.3f} ({m['length_iqr']:.3f})"
            wpts_str = f"{m['waypoints_median']}"
            dur_str = f"{m['duration_median']:.3f}"
        else:
            time_str = f"{m['time_median']:.4f} (N/A)"
            len_str = "N/A"
            wpts_str = "0"
            dur_str = "N/A"

        row = [
            name[: col_widths[0]].ljust(col_widths[0]),
            succ.center(col_widths[1]),
            time_str.rjust(col_widths[2]),
            len_str.rjust(col_widths[3]),
            wpts_str.rjust(col_widths[4]),
            dur_str.rjust(col_widths[5]),
        ]
        print(" | ".join(row))

    print("=" * 105)

    settings = [(name, m["settings"]) for name, m in results.items() if m.get("settings")]
    if settings:
        print("\nSettings (a ranking holds for these, this problem and these seeds; change one and it can change):")
        for name, text in settings:
            print(f"  {name}: {text}")

    successful = [(name, r) for name, r in results.items() if r["n_success"] > 0]
    if successful:
        print("\nTop 3 fastest planners (by median planning time):")
        for i, (name, m) in enumerate(sorted(successful, key=lambda x: x[1]["time_median"])[:3], 1):
            print(f"  {i}. {name:20s}: {m['time_median']:.4f}s (IQR {m['time_iqr']:.4f}s)")

        by_len = sorted(successful, key=lambda x: x[1]["length_median"])
        print(f"\nShortest median path: {by_len[0][0]} ({by_len[0][1]['length_median']:.3f} rad)")
