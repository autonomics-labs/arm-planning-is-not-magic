"""
OMPL geometric planners in one table-driven wrapper.

Instead of duplicating boilerplate across one class per algorithm, every OMPL
planner shares the exact same setup:
1. Build an OMPL RealVectorStateSpace from joint limits
2. Attach a StateValidityChecker delegating to JointStateSpace.is_valid
3. Instantiate the requested algorithm from PLANNERS
4. Solve (optionally seeded via ompl.util.RNG.setSeed) and extract the path
"""

import time
import warnings
from typing import Any, Callable, Dict, Iterable, List, Optional

import numpy as np

try:
    from ompl import base as ob  # type: ignore
    from ompl import geometric as og  # type: ignore
    from ompl import util as ou  # type: ignore
except ImportError as exc:
    raise ImportError(
        "OMPL Python bindings are required. Install via: pip install ompl"
    ) from exc


# Each entry maps a human-readable algorithm name to the matching OMPL class.
# Note: OMPL's PyPI wheels do not expose EST, BiTRRT, or LBTRRT, so they are
# intentionally omitted rather than aliased to a different algorithm.
PLANNERS: Dict[str, Any] = {
    "RRT": og.RRT,
    "RRT-Connect": og.RRTConnect,
    "RRT*": og.RRTstar,
    "PRM": og.PRM,
    "KPIECE1": og.KPIECE1,
    "BKPIECE1": og.BKPIECE1,
}

# Single-tree RRT* spends much of its budget rewiring for optimality rather than
# aggressively connecting to the goal. Raising goal-sampling bias (OMPL default
# is 0.05) and default range helps the tree reach the goal in tight scenes.
_PLANNER_TUNING: Dict[str, Dict[str, Any]] = {
    "RRT*": {
        "goal_bias": 0.2,
        "default_range": 1.0,
        "objective": ob.PathLengthOptimizationObjective,
    },
}


class _StateValidityChecker(ob.StateValidityChecker):
    """Bridge OMPL state validity queries to our JointStateSpace."""

    def __init__(self, si, state_space, dim: int):
        super().__init__(si)
        self._state_space = state_space
        self._dim = dim

    def isValid(self, state) -> bool:
        q = np.array([state[i] for i in range(self._dim)])
        return bool(self._state_space.is_valid(q))


class OMPLPlanner:
    """Data-driven wrapper around OMPL's geometric motion planners."""

    def __init__(
        self,
        state_space,
        algorithm: str = "RRT-Connect",
        step_size: Optional[float] = None,
        seed: Optional[int] = None,
    ):
        """
        Initialize an OMPL planner.

        Args:
            state_space: JointStateSpace instance
            algorithm: Key in PLANNERS (e.g. "RRT", "RRT-Connect", "RRT*", "PRM", "KPIECE1", "BKPIECE1")
            step_size: Optional max extension step size in radians
            seed: Optional RNG seed passed to ompl.util.RNG.setSeed before planning
        """
        if algorithm not in PLANNERS:
            raise ValueError(
                f"Unknown planner {algorithm!r}. Available: {list(PLANNERS)}"
            )
        if seed is not None and seed < 1:
            raise ValueError("seed must be >= 1 (OMPL ignores seed 0)")
        self.state_space = state_space
        self.robot = state_space.robot
        self.dim = state_space.dim
        self.algorithm = algorithm
        self.step_size = step_size
        self.seed = seed
        self._planner = None

    @property
    def name(self) -> str:
        """Human-readable algorithm name."""
        return self.algorithm

    def _build_space_information(self):
        """Create and configure OMPL SpaceInformation from robot joint limits."""
        ompl_space = ob.RealVectorStateSpace(self.dim)
        bounds = ob.RealVectorBounds(self.dim)
        lower, upper = self.robot.joint_limits()
        for i in range(self.dim):
            bounds.setLow(i, float(lower[i]))
            bounds.setHigh(i, float(upper[i]))
        ompl_space.setBounds(bounds)

        si = ob.SpaceInformation(ompl_space)
        # Keep a Python reference so the C++ pointer stays alive for si's lifetime.
        self._validity_checker = _StateValidityChecker(si, self.state_space, self.dim)
        si.setStateValidityChecker(self._validity_checker)
        si.setup()
        return si

    def _create_planner(self, si, pdef):
        """Instantiate and configure the underlying OMPL planner."""
        planner = PLANNERS[self.algorithm](si)
        tuning = _PLANNER_TUNING.get(self.algorithm, {})

        if "objective" in tuning:
            pdef.setOptimizationObjective(tuning["objective"](si))
        if "goal_bias" in tuning and hasattr(planner, "setGoalBias"):
            planner.setGoalBias(tuning["goal_bias"])

        step = self.step_size if self.step_size is not None else tuning.get("default_range")
        if step is not None and hasattr(planner, "setRange"):
            planner.setRange(step)

        return planner

    def plan(
        self,
        q_start: np.ndarray,
        q_goal: np.ndarray,
        timeout: float = 1.0,
    ) -> Optional[List[np.ndarray]]:
        """
        Plan a collision-free joint-space path.

        Args:
            q_start: Start configuration, shape (dof,)
            q_goal: Goal configuration, shape (dof,)
            timeout: Planning time limit in seconds

        Returns:
            List of joint configurations, or None if no exact solution was found
        """
        if self.seed is not None:
            ou.RNG.setSeed(self.seed)

        si = self._build_space_information()

        start = si.allocState()
        goal = si.allocState()
        for i in range(self.dim):
            start[i] = float(q_start[i])
            goal[i] = float(q_goal[i])

        pdef = ob.ProblemDefinition(si)
        pdef.setStartAndGoalStates(start, goal)

        planner = self._create_planner(si, pdef)
        self._planner = planner
        planner.setProblemDefinition(pdef)
        planner.setup()

        solved = planner.solve(timeout)
        if not solved or not pdef.hasExactSolution():
            return None

        path_geometric = pdef.getSolutionPath()
        path_geometric.interpolate()
        return [
            np.array([state[i] for i in range(self.dim)])
            for state in path_geometric.getStates()
        ]


def compute_path_length(path: Optional[List[np.ndarray]]) -> float:
    """Compute total Euclidean joint-space length of a waypoint path."""
    if path is None or len(path) < 2:
        return 0.0
    return float(sum(np.linalg.norm(path[i + 1] - path[i]) for i in range(len(path) - 1)))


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
    postprocess: Optional[Callable[[List[np.ndarray]], List[np.ndarray]]] = None,
    parameterizer: Optional[Any] = None,
) -> Dict[str, Dict[str, Any]]:
    """
    Benchmark OMPL planners across repeated seeded runs.

    Returns per-algorithm summary metrics (success rate, median and IQR of
    planning time and path length) plus a representative path/trajectory for
    visualization.
    """
    names = list(planners) if planners is not None else list(PLANNERS)
    per_planner_kwargs = planner_kwargs or {}
    results: Dict[str, Dict[str, Any]] = {}

    for name in names:
        extra = per_planner_kwargs.get(name, {})
        run_timeout = float(extra.get("timeout", timeout))
        run_step = extra.get("step_size", step_size)
        runs = []

        for run_idx in range(n_runs):
            run_seed = None if seed is None else seed + run_idx
            planner = OMPLPlanner(
                state_space,
                algorithm=name,
                step_size=run_step,
                seed=run_seed,
            )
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
            # Pick the median-time successful run as the representative path
            rep = sorted(ok, key=lambda r: r["planning_time"])[n_ok // 2]
        else:
            t_med = float(np.median([r["planning_time"] for r in runs])) if runs else 0.0
            t_q25 = t_q75 = t_med
            l_med = l_q25 = l_q75 = 0.0
            d_med = d_q25 = d_q75 = 0.0
            waypoints = np.array([0])
            rep = runs[0] if runs else {
                "path": None,
                "trajectory": None,
                "timestamps": None,
            }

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
            # Compatibility fields for single-run visualizers
            "planning_time": float(t_med),
            "path_length": float(l_med),
            "num_waypoints": int(np.median(waypoints)),
            "trajectory_duration": float(d_med),
            "duration": float(d_med),
            "path": rep["path"],
            "trajectory": rep["trajectory"],
            "timestamps": rep["timestamps"],
            "runs": runs,
        }

    return results
