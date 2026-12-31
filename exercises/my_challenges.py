"""Your challenge entries. They start out working but naive: make them better!

Score them with:  python -m exercises challenge   (rules and scenes: exercises/challenges.py)
"""


from parameterization import ToppraTimeParameterizer
from planners import ScratchPlanner


def plan(state_space, q_start, q_goal):
    """Return a collision-free path [q_start, ..., q_goal] (list of 6-joint arrays).

    Scored on: collision checks used (every call into the collision checker counts, however you reach it),
    and path length. Run on 3 scene variants; the score is the median.
    Ideas: a bidirectional planner, a bigger step, shortcutting the result,
    or checking edges midpoint-first so a blocked edge is rejected early.
    Careful: every edge you return is re-verified every 0.02 rad, so skimping on edge checks
    gets your path disqualified if it clips an obstacle.
    """
    return ScratchPlanner(state_space, "RRT", seed=1, max_iters=30000).plan(q_start, q_goal, timeout=30.0)


def time_path(path, v_max, a_max):
    """Return (t, q): a trajectory along `path` that respects v_max and a_max. Scored on duration.

    This starter stops at every waypoint. You may round the corners, but stay within
    0.01 rad of the path (see docs/08_toppra.md).
    """
    return ToppraTimeParameterizer(v_max, a_max, n_samples=400, mode="stop_at_waypoints").compute(path)


def gentle_time_path(path, v_max, a_max, deadline):
    """Return (t, q) by the deadline. Minimise the peak absolute acceleration over all joints.

    The starter runs at full speed. How could you use the spare time to reduce acceleration
    without moving a single waypoint?
    """
    return ToppraTimeParameterizer(v_max, a_max, n_samples=400).compute(path)
