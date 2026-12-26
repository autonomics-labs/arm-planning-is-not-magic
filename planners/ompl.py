"""
OMPL geometric planners in one table-driven wrapper.

Instead of duplicating boilerplate across one class per algorithm, every OMPL
planner shares the exact same setup:
1. Build an OMPL RealVectorStateSpace from joint limits
2. Attach a StateValidityChecker delegating to JointStateSpace.is_valid
3. Instantiate the requested algorithm from PLANNERS
4. Solve (optionally seeded once per process via ``ompl.util.RNG.setSeed``) and extract the path
"""

import warnings
from typing import Any, Dict, List, Optional

import numpy as np

from planners.benchmark import benchmark, print_comparison_table  # noqa: F401
from planners.scratch import compute_path_length  # noqa: F401

try:
    from ompl import base as ob  # type: ignore
    from ompl import geometric as og  # type: ignore
    from ompl import util as ou  # type: ignore
except ImportError as exc:
    raise ImportError(
        "OMPL Python bindings are required. Install via: pip install ompl"
    ) from exc

# The PyPI wheel logs at LOG_DEBUG, so every solve printed OMPL's own "Debug:" and "Info:" lines between the course's
# output. Keep its warnings and errors. To see everything again: ou.setLogLevel(ou.LogLevel.LOG_DEBUG).
ou.setLogLevel(ou.LogLevel.LOG_WARN)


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

# Anytime planners (chapter 13): they keep improving until the time budget ends, so they are kept out of PLANNERS,
# which ``benchmark()`` runs for one second each. ``OMPLPlanner`` accepts either dict.
ANYTIME_PLANNERS: Dict[str, Any] = {
    "Informed RRT*": og.InformedRRTstar,
    "BIT*": og.BITstar,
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
    "Informed RRT*": {
        "goal_bias": 0.2,
        "default_range": 1.0,
        "objective": ob.PathLengthOptimizationObjective,
    },
    "BIT*": {"objective": ob.PathLengthOptimizationObjective},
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


# OMPL initializes a process-wide master RNG once on first use and ignores any
# subsequent ompl.util.RNG.setSeed() call in the same process.
_OMPL_RNG_LOCKED = False


def seed_once(seed: Optional[int]) -> None:
    """Seed OMPL's process-wide RNG if nothing has used it yet; warn if a seed comes too late.

    Every OMPL planner in this repo (``OMPLPlanner``, ``planners.constrained``) calls this before solving.
    """
    global _OMPL_RNG_LOCKED
    if seed is not None:
        if not _OMPL_RNG_LOCKED:
            ou.RNG.setSeed(seed)
        else:
            warnings.warn(
                "OMPL honours ompl.util.RNG.setSeed() only once per process; "
                "subsequent in-process runs are not deterministically re-seeded. "
                "Use a fresh subprocess or ScratchPlanner for independent per-run seeds.",
                RuntimeWarning,
                stacklevel=3,
            )
    _OMPL_RNG_LOCKED = True


class OMPLPlanner:
    """Data-driven wrapper around OMPL's geometric motion planners."""

    def __init__(
        self,
        state_space,
        algorithm: str = "RRT-Connect",
        step_size: Optional[float] = None,
        seed: Optional[int] = None,
        edge_step: float = 0.05,
    ):
        """
        Initialize an OMPL planner.

        Args:
            state_space: JointStateSpace instance
            algorithm: Key in PLANNERS (e.g. "RRT", "RRT-Connect", "RRT*", "PRM", "KPIECE1", "BKPIECE1")
                or in ANYTIME_PLANNERS ("Informed RRT*", "BIT*": they use the whole ``timeout``)
            step_size: Optional max extension step size in radians
            edge_step: Check every edge for collisions at least every ``edge_step`` radians,
                the same resolution ``smooth_path`` re-checks a path at. OMPL's own default
                is 1 % of the space's extent (about 0.3 rad for the UR5's ±2π joints), which lets
                an edge clip a thin obstacle between two checks.
            seed: Optional process-wide seed for ``ompl.util.RNG.setSeed``.
                OMPL only honours ``setSeed`` before the first planner/RNG runs in
                a process; subsequent seeded calls in the same process warn and run
                without re-seeding. Use ``ScratchPlanner`` for isolated per-run seeds.
        """
        if algorithm not in PLANNERS and algorithm not in ANYTIME_PLANNERS:
            raise ValueError(
                f"Unknown planner {algorithm!r}. Available: {list(PLANNERS) + list(ANYTIME_PLANNERS)}"
            )
        if not np.isfinite(edge_step) or edge_step <= 0:
            raise ValueError("edge_step must be finite and > 0")
        if seed is not None and seed < 1:
            raise ValueError("seed must be >= 1 (OMPL ignores seed 0)")
        self.state_space = state_space
        self.robot = state_space.robot
        self.dim = state_space.dim
        self.algorithm = algorithm
        self.step_size = step_size
        self.seed = seed
        self.edge_step = float(edge_step)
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
        # OMPL checks an edge every (resolution x maximum extent) radians: its "longest valid
        # segment". Its default resolution, 1 % of the extent, is about 0.3 rad on the UR5's ±2π
        # joints, coarse enough for an edge to pass through demo 00's slab between two checks
        # (1 to 5 of every 20 seeded paths did, #86). 0.05 rad is the step smooth_path re-checks
        # at and the edge step of chapter 04, so every path OMPL returns survives the rest of the
        # pipeline.
        si.setStateValidityCheckingResolution(self.edge_step / si.getMaximumExtent())
        si.setup()
        return si

    def _create_planner(self, si, pdef):
        """Instantiate and configure the underlying OMPL planner."""
        planner = {**PLANNERS, **ANYTIME_PLANNERS}[self.algorithm](si)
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
        Plan a joint-space path whose every edge passed the collision check at ``edge_step`` resolution.

        That check is discrete (docs/04, section 8): it tests points along each edge, so an obstacle thinner than
        what the arm sweeps through in one ``edge_step`` can slip between two of them.

        Args:
            q_start: Start configuration, shape (dof,)
            q_goal: Goal configuration, shape (dof,)
            timeout: Planning time limit in seconds

        Returns:
            List of joint configurations, or None if no exact solution was found
        """
        seed_once(self.seed)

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
