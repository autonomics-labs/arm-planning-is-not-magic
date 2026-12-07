"""Constrained planning with OMPL's projection and atlas state spaces (chapter 11). Needs OMPL.

A constraint is a function F(q) that is zero exactly on the allowed configurations, such as ``core.cartesian.upright``.
Those configurations form a thin surface (a manifold) in joint space: uniform samples almost never land on it, so
plain RRT can't plan on it. OMPL offers two ways to stay on it (Kingston, Moll & Kavraki, IJRR 2019):

* ``"projection"``: take an ordinary step, then pull the result back onto the surface with Newton steps on F.
* ``"atlas"``: build local tangent planes ("charts") of the surface as it goes, sample on those, then project.

The planner itself is plain RRT-Connect; only the state space changes. ``delta`` is the step along the surface
between the states OMPL checks.
"""

import time
from typing import Callable, Optional, Tuple

import numpy as np

from planners.ompl import seed_once

try:
    from ompl import base as ob  # type: ignore
    from ompl import geometric as og  # type: ignore
except ImportError as exc:
    raise ImportError("OMPL Python bindings are required. Install via: pip install ompl") from exc


class _Constraint(ob.Constraint):
    def __init__(self, error: Callable[[np.ndarray], np.ndarray], dimension: int, equations: int):
        super().__init__(dimension, equations)
        self._error, self._dimension = error, dimension

    def function(self, x, out):
        values = self._error(np.array([x[i] for i in range(self._dimension)]))
        for i, value in enumerate(values):
            out[i] = float(value)


class _Validity(ob.StateValidityChecker):
    def __init__(self, si, is_valid: Callable[[np.ndarray], bool], dimension: int):
        super().__init__(si)
        self._is_valid, self._dimension = is_valid, dimension

    def isValid(self, state) -> bool:
        return bool(self._is_valid(np.array([state[i] for i in range(self._dimension)])))


def plan_constrained(state_space, error, equations: int, q_start, q_goal, *, method: str = "atlas",
                     delta: float = 0.05, tolerance: float = 1e-4, timeout: float = 30.0,
                     seed: Optional[int] = None, is_valid: Optional[Callable[[np.ndarray], bool]] = None,
                     edge_step: float = 0.05) -> Tuple[Optional[np.ndarray], float]:
    """Plan from ``q_start`` to ``q_goal`` while ``error(q)`` (``equations`` values) stays within ``tolerance`` of 0.

    Both endpoints must already satisfy the constraint. ``state_space`` gives the joint bounds, and its ``is_valid``
    checks states unless you pass your own ``is_valid(q)`` (e.g. one that also checks an object the robot holds).

    Returns ``(path, seconds)``: the path is an (N, 6) array of states at most ``delta`` apart along the surface, or
    None when no path was found in ``timeout`` seconds. The states are on the surface, but the robot moves between
    them in straight joint-space lines, so every edge is re-checked every ``edge_step`` rad, like the rest of the
    course's planners (chapter 04). A path with a colliding edge is not returned (None).

    Raises ``ValueError`` at once if an endpoint is more than ``tolerance`` off the constraint, or not valid: OMPL
    would otherwise search until the timeout and return nothing, which looks like "no path exists" (#97).
    """
    if method not in ("atlas", "projection"):
        raise ValueError('method must be "atlas" or "projection"')
    is_valid = is_valid if is_valid is not None else state_space.is_valid
    for name, q in (("q_start", q_start), ("q_goal", q_goal)):
        q = np.asarray(q, dtype=float)
        off = float(np.linalg.norm(np.asarray(error(q), dtype=float)))   # OMPL's own measure (isSatisfied)
        if not off <= tolerance:                           # also catches NaN
            raise ValueError(f"{name} is {off:.2e} off the constraint (tolerance {tolerance:g}): both ends must "
                             "satisfy it, e.g. by IK for the constrained tool pose")
        if not is_valid(q):
            raise ValueError(f"{name} is not valid: it collides or is outside the joint limits")
    seed_once(seed)                                        # before any OMPL object: building charts samples too
    lower, upper = state_space.lower, state_space.upper
    dimension = len(lower)
    ambient = ob.RealVectorStateSpace(dimension)
    bounds = ob.RealVectorBounds(dimension)
    for i in range(dimension):
        bounds.setLow(i, float(lower[i]))
        bounds.setHigh(i, float(upper[i]))
    ambient.setBounds(bounds)
    constraint = _Constraint(error, dimension, equations)
    constraint.setTolerance(tolerance)
    space = (ob.AtlasStateSpace if method == "atlas" else ob.ProjectedStateSpace)(ambient, constraint)
    space.setDelta(delta)
    si = ob.ConstrainedSpaceInformation(space)
    checker = _Validity(si, is_valid, dimension)           # keep a reference: OMPL holds it only weakly
    si.setStateValidityChecker(checker)
    si.setup()

    start, goal = si.allocState(), si.allocState()
    start.copy([float(v) for v in q_start])                # constrained states take values only through copy()
    goal.copy([float(v) for v in q_goal])
    if method == "atlas":
        space.anchorChart(start)
        space.anchorChart(goal)
    problem = ob.ProblemDefinition(si)
    problem.setStartAndGoalStates(start, goal)
    planner = og.RRTConnect(si)
    planner.setProblemDefinition(problem)
    planner.setup()

    t0 = time.perf_counter()
    solved = planner.solve(timeout)
    seconds = time.perf_counter() - t0
    if not solved or not problem.hasExactSolution():
        return None, seconds
    path = problem.getSolutionPath()
    path.interpolate()                                     # states at most delta apart, all on the surface
    states = np.array([[state[i] for i in range(dimension)] for state in path.getStates()])
    for a, b in zip(states, states[1:]):
        steps = max(1, int(np.ceil(np.linalg.norm(b - a) / edge_step)))
        if not all(is_valid(a + (b - a) * k / steps) for k in range(1, steps)):
            return None, seconds
    return states, seconds
