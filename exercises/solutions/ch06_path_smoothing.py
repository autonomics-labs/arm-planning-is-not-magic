"""REFERENCE SOLUTION. Chapter 06 — Path smoothing: greedy shortcutting.

A planner's path zig-zags. Shortcutting asks: from waypoint i, what is the FARTHEST
waypoint j I can reach in a straight line without hitting anything? Jump there, repeat.
This deterministic "greedy" version always keeps the start and the goal, and only ever
keeps waypoints from the original path (it never invents new ones).

Run the checks with:  python -m exercises check 06
"""


def shortcut(path, edge_is_free):
    """Return a shorter list of waypoints from `path` whose straight edges are all free.

    path:         list of configurations [q0, q1, ..., qN]
    edge_is_free: function (qa, qb) -> True if the straight segment qa-qb is collision-free

    Hint: start at i = 0. Look for the largest j > i with edge_is_free(path[i], path[j])
    (path[i] -> path[i+1] is always free: it came from the planner). Append path[j], set i = j.
    """
    result = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not edge_is_free(path[i], path[j]):
            j -= 1
        result.append(path[j])
        i = j
    return result
