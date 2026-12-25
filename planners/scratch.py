"""
From-scratch sampling-based motion planners in plain NumPy.

Every algorithm builds directly on ``JointStateSpace``:
- ``sample_uniform(rng)`` for random C-space samples
- ``distance(q1, q2)`` and ``interpolate(q1, q2, alpha)`` for steering
- ``discretize(q1, q2, edge_step)`` and ``is_valid(q)`` for edge collision checks

No external planning library (like OMPL) is used here — this is the readable
reference implementation paired with ``planners/ompl.py`` (the production C++
version for benchmarking).
"""

import heapq
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from core.robot_model import euclidean_distance

EventCallback = Callable[[str, Dict[str, Any]], None]


def compute_path_length(path: Optional[List[np.ndarray]]) -> float:
    """Compute total Euclidean joint-space length of a waypoint path."""
    if path is None or len(path) < 2:
        return 0.0
    return float(sum(euclidean_distance(path[i + 1], path[i]) for i in range(len(path) - 1)))


@dataclass
class Tree:
    """Search tree storing configurations, parent indices, and root-to-node costs."""

    nodes: List[np.ndarray] = field(default_factory=list)
    parents: List[int] = field(default_factory=list)
    costs: List[float] = field(default_factory=list)
    _buf: Optional[np.ndarray] = field(default=None, repr=False, compare=False)  # nodes as one growing array
    _filled: int = field(default=0, repr=False, compare=False)

    @classmethod
    def rooted_at(cls, q_root: np.ndarray) -> "Tree":
        return cls(nodes=[q_root.copy()], parents=[-1], costs=[0.0])

    def add(self, q: np.ndarray, parent: int, edge_cost: float) -> int:
        idx = len(self.nodes)
        self.nodes.append(q.copy())
        self.parents.append(parent)
        self.costs.append(self.costs[parent] + edge_cost)
        return idx

    def _view(self) -> np.ndarray:
        """All nodes as an (n, dim) array, without rebuilding it from the list on every query."""
        n = len(self.nodes)
        have = self._filled
        if have < n:
            if self._buf is None or n > len(self._buf):
                grown = np.empty((max(16, 2 * n), len(self.nodes[0])))  # doubling: amortised O(1) per add
                if have:
                    grown[:have] = self._buf[:have]
                self._buf = grown
            self._buf[have:n] = self.nodes[have:n]
            self._filled = n
        return self._buf[:n]

    def nearest(self, q: np.ndarray) -> int:
        # Vectorized Euclidean distance over nodes — fast as the tree grows.
        dists = np.linalg.norm(self._view() - q, axis=1)
        return int(np.argmin(dists))

    def near(self, q: np.ndarray, radius: float, max_neighbors: int = 5) -> List[int]:
        dists = np.linalg.norm(self._view() - q, axis=1)
        within = np.flatnonzero(dists <= radius)
        if len(within) > max_neighbors:
            within = within[np.argsort(dists[within])[:max_neighbors]]
        return [int(i) for i in within]

    def rewire(self, idx: int, new_parent: int, edge_cost: float) -> None:
        delta = (self.costs[new_parent] + edge_cost) - self.costs[idx]
        self.parents[idx] = new_parent
        # Propagate the cost shift down the subtree so path costs remain exact.
        stack = [idx]
        while stack:
            cur = stack.pop()
            self.costs[cur] += delta
            for child, parent in enumerate(self.parents):
                if parent == cur:
                    stack.append(child)

    def path_to(self, idx: int) -> List[np.ndarray]:
        path = []
        while idx != -1:
            path.append(self.nodes[idx].copy())
            idx = self.parents[idx]
        path.reverse()
        return path


def _emit(on_event: Optional[EventCallback], kind: str, **data: Any) -> None:
    if on_event is not None:
        on_event(kind, data)


def _is_valid(state_space, q: np.ndarray, stats: Dict[str, Any]) -> bool:
    stats["collision_checks"] += 1
    return bool(state_space.is_valid(q))


def _bisect_indices(lo: int, hi: int) -> List[int]:
    """Visit midpoints before linear neighbours so blocked edges fail in fewer checks."""
    order: List[int] = []
    queue = [(lo, hi)]
    for a, b in queue:
        if a > b:
            continue
        mid = (a + b) // 2
        order.append(mid)
        if a < mid:
            queue.append((a, mid - 1))
        if mid < b:
            queue.append((mid + 1, b))
    return order


def _edge_free(
    state_space, q_from: np.ndarray, q_to: np.ndarray, edge_step: float, stats: Dict[str, Any]
) -> bool:
    pts = state_space.discretize(q_from, q_to, edge_step)
    if len(pts) <= 1:
        return True
    if getattr(state_space, "batch_edges", False):         # chapter 15: opt-in, same verdict
        return _edge_free_batched(state_space, pts, stats)
    # Check endpoint first, then interior samples in bisection order for early collision exit.
    if not _is_valid(state_space, pts[-1], stats):
        return False
    for idx in _bisect_indices(1, len(pts) - 2):
        if not _is_valid(state_space, pts[idx], stats):
            return False
    return True


def _edge_free_batched(state_space, pts: List[np.ndarray], stats: Dict[str, Any], first: int = 4) -> bool:
    """The same samples in the same order, checked in two NumPy calls: a first chunk (the endpoint, then
    bisection order) so a blocked edge still exits early, then everything else."""
    order = [len(pts) - 1] + _bisect_indices(1, len(pts) - 2)
    for chunk in (order[:first], order[first:]):
        if chunk:
            stats["collision_checks"] += len(chunk)
            if not state_space.is_valid_batch(np.array([pts[i] for i in chunk])).all():
                return False
    return True


def _space_extent(state_space) -> float:
    return euclidean_distance(state_space.upper, state_space.lower)


def _default_step_size(state_space) -> float:
    # Scale step size to C-space diameter (~15% of extent, capped at 2.5 rad)
    # so 2D planes and 6D UR5 arms cross free space without overshooting obstacles.
    return min(2.5, max(0.2, 0.15 * _space_extent(state_space)))


def _steer(state_space, q_near: np.ndarray, q_rand: np.ndarray, step_size: float) -> np.ndarray:
    dist = float(state_space.distance(q_near, q_rand))
    if dist <= step_size:
        return q_rand.copy()
    return state_space.interpolate(q_near, q_rand, step_size / dist)


def _make_stats() -> Dict[str, Any]:
    return {"iterations": 0, "collision_checks": 0, "nodes": 0, "planning_time": 0.0}


def rrt(
    state_space,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    *,
    step_size: Optional[float] = None,
    edge_step: float = 0.1,
    goal_bias: float = 0.2,
    max_iters: int = 8000,
    timeout: float = 5.0,
    seed: Optional[int] = None,
    on_event: Optional[EventCallback] = None,
) -> Tuple[Optional[List[np.ndarray]], Dict[str, Any]]:
    """Single-tree RRT using Voronoi bias (sparse regions attract uniform samples)."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    stats = _make_stats()
    step = _default_step_size(state_space) if step_size is None else float(step_size)

    if not _is_valid(state_space, q_start, stats) or not _is_valid(state_space, q_goal, stats):
        stats["planning_time"] = time.perf_counter() - t0
        return None, stats

    tree = Tree.rooted_at(q_start)
    if float(state_space.distance(q_start, q_goal)) <= step and _edge_free(
        state_space, q_start, q_goal, edge_step, stats
    ):
        goal_idx = tree.add(q_goal, 0, float(state_space.distance(q_start, q_goal)))
        _emit(on_event, "connect", q_from=q_start, q_to=q_goal)
        stats.update(nodes=len(tree.nodes), planning_time=time.perf_counter() - t0)
        return tree.path_to(goal_idx), stats

    for it in range(1, max_iters + 1):
        if time.perf_counter() - t0 >= timeout:
            break
        stats["iterations"] = it

        # Goal bias finishes the path once near q_goal; uniform samples drive Voronoi exploration.
        q_rand = q_goal.copy() if rng.random() < goal_bias else state_space.sample_uniform(rng)
        _emit(on_event, "sample", q=q_rand, iteration=it)

        near_idx = tree.nearest(q_rand)
        q_near = tree.nodes[near_idx]
        q_new = _steer(state_space, q_near, q_rand, step)
        if float(state_space.distance(q_near, q_new)) <= 1e-9:
            continue
        if not _edge_free(state_space, q_near, q_new, edge_step, stats):
            continue

        new_idx = tree.add(q_new, near_idx, float(state_space.distance(q_near, q_new)))
        _emit(on_event, "extend", q_from=q_near, q_to=q_new, tree="start")

        if float(state_space.distance(q_new, q_goal)) <= step and _edge_free(
            state_space, q_new, q_goal, edge_step, stats
        ):
            goal_idx = (
                new_idx
                if np.allclose(q_new, q_goal)
                else tree.add(q_goal, new_idx, float(state_space.distance(q_new, q_goal)))
            )
            _emit(on_event, "connect", q_from=q_new, q_to=q_goal)
            stats.update(nodes=len(tree.nodes), planning_time=time.perf_counter() - t0)
            return tree.path_to(goal_idx), stats

    stats.update(nodes=len(tree.nodes), planning_time=time.perf_counter() - t0)
    return None, stats


def rrt_connect(
    state_space,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    *,
    step_size: Optional[float] = None,
    edge_step: float = 0.1,
    max_iters: int = 5000,
    timeout: float = 5.0,
    seed: Optional[int] = None,
    on_event: Optional[EventCallback] = None,
) -> Tuple[Optional[List[np.ndarray]], Dict[str, Any]]:
    """Bidirectional RRT-Connect: alternate extending one tree and greedily connecting the other."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    stats = _make_stats()
    step = _default_step_size(state_space) if step_size is None else float(step_size)

    if not _is_valid(state_space, q_start, stats) or not _is_valid(state_space, q_goal, stats):
        stats["planning_time"] = time.perf_counter() - t0
        return None, stats

    tree_a, tree_b = Tree.rooted_at(q_start), Tree.rooted_at(q_goal)
    swapped = False

    for it in range(1, max_iters + 1):
        if time.perf_counter() - t0 >= timeout:
            break
        stats["iterations"] = it

        q_rand = state_space.sample_uniform(rng)
        _emit(on_event, "sample", q=q_rand, iteration=it)

        near_a = tree_a.nearest(q_rand)
        q_near = tree_a.nodes[near_a]
        q_new = _steer(state_space, q_near, q_rand, step)

        if float(state_space.distance(q_near, q_new)) > 1e-9 and _edge_free(
            state_space, q_near, q_new, edge_step, stats
        ):
            idx_a = tree_a.add(q_new, near_a, float(state_space.distance(q_near, q_new)))
            _emit(on_event, "extend", q_from=q_near, q_to=q_new, tree="goal" if swapped else "start")

            # Greedily march tree_b straight toward q_new until it arrives or hits an obstacle.
            idx_b = tree_b.nearest(q_new)
            while time.perf_counter() - t0 < timeout:
                cur = tree_b.nodes[idx_b]
                dist = float(state_space.distance(cur, q_new))
                if dist <= 1e-9:
                    _emit(on_event, "connect", q_from=cur, q_to=q_new)
                    path_a, path_b = tree_a.path_to(idx_a), tree_b.path_to(idx_b)
                    full = (path_b + path_a[::-1][1:]) if swapped else (path_a + path_b[::-1][1:])
                    stats.update(
                        nodes=len(tree_a.nodes) + len(tree_b.nodes),
                        planning_time=time.perf_counter() - t0,
                    )
                    return full, stats
                q_step = q_new.copy() if dist <= step else _steer(state_space, cur, q_new, step)
                if not _edge_free(state_space, cur, q_step, edge_step, stats):
                    break
                idx_b = tree_b.add(q_step, idx_b, float(state_space.distance(cur, q_step)))
                _emit(on_event, "extend", q_from=cur, q_to=q_step, tree="start" if swapped else "goal")

        # Balance growth so neither tree stalls behind an obstacle.
        tree_a, tree_b = tree_b, tree_a
        swapped = not swapped

    stats.update(nodes=len(tree_a.nodes) + len(tree_b.nodes), planning_time=time.perf_counter() - t0)
    return None, stats


def rrt_star(
    state_space,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    *,
    step_size: Optional[float] = None,
    edge_step: float = 0.1,
    goal_bias: float = 0.25,
    rewire_radius: Optional[float] = None,
    refine_iters: int = 50,
    max_iters: int = 8000,
    timeout: float = 5.0,
    seed: Optional[int] = None,
    on_event: Optional[EventCallback] = None,
    max_neighbors: int = 5,
    anytime: bool = False,
    sampler: Optional[Callable[[np.random.Generator, float], np.ndarray]] = None,
) -> Tuple[Optional[List[np.ndarray]], Dict[str, Any]]:
    """RRT* as a teaching version: RRT plus RRT*'s best-parent choice and local rewiring.

    It is not asymptotically optimal. Proper RRT* lets its rewiring radius shrink only so fast that the number of
    neighbours still grows like log n; this one uses a fixed radius, at most 5 neighbours, and stops ``refine_iters``
    (50) iterations after its first path. It shortens paths, but it doesn't converge to the shortest one: see chapter
    05's "How far from optimal?" box (docs/05_sampling_based_planning.md).

    Opt-in extras, all off by default (the default run is unchanged): ``max_neighbors`` caps the neighbours
    considered per new node; ``anytime=True`` keeps refining until ``max_iters`` or ``timeout`` instead of stopping
    ``refine_iters`` after the first path; ``sampler(rng, best_cost)`` replaces the uniform draw once a path exists
    (chapter 13's informed sampling, ``planners/informed.py``). With ``anytime`` or ``sampler`` set,
    ``stats["history"]`` lists ``(seconds, iteration, collision_checks, cost)`` each time the goal's cost drops.
    """
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    stats = _make_stats()
    step = _default_step_size(state_space) if step_size is None else float(step_size)
    radius = (1.3 * step) if rewire_radius is None else float(rewire_radius)

    if not _is_valid(state_space, q_start, stats) or not _is_valid(state_space, q_goal, stats):
        stats["planning_time"] = time.perf_counter() - t0
        return None, stats

    tree = Tree.rooted_at(q_start)
    goal_idx: Optional[int] = None
    first_found_iter: Optional[int] = None
    history: Optional[List[Tuple[float, int, int, float]]] = [] if (anytime or sampler is not None) else None
    best_cost = np.inf

    def _record(it: int) -> None:
        # The goal's cost can drop without a new path (rewiring an ancestor), so read it from the tree.
        nonlocal best_cost
        if history is not None and goal_idx is not None and tree.costs[goal_idx] < best_cost - 1e-9:
            best_cost = tree.costs[goal_idx]
            history.append((time.perf_counter() - t0, it, stats["collision_checks"], best_cost))

    for it in range(1, max_iters + 1):
        _record(it - 1)
        if time.perf_counter() - t0 >= timeout:
            break
        if not anytime and first_found_iter is not None and (it - first_found_iter) > refine_iters:
            break
        stats["iterations"] = it

        bias = 0.05 if goal_idx is not None else goal_bias
        if rng.random() < bias:
            q_rand = q_goal.copy()
        elif sampler is not None and goal_idx is not None:
            q_rand = sampler(rng, tree.costs[goal_idx])
        else:
            q_rand = state_space.sample_uniform(rng)
        _emit(on_event, "sample", q=q_rand, iteration=it)

        near_idx = tree.nearest(q_rand)
        q_new = _steer(state_space, tree.nodes[near_idx], q_rand, step)
        if float(state_space.distance(tree.nodes[near_idx], q_new)) <= 1e-9:
            continue
        if not _edge_free(state_space, tree.nodes[near_idx], q_new, edge_step, stats):
            continue

        # Bounded neighbor radius/count keeps per-iteration collision checks affordable in 6D.
        candidates = tree.near(q_new, radius, max_neighbors=max_neighbors)
        if near_idx not in candidates:
            candidates.append(near_idx)

        best_parent, best_edge_cost = near_idx, float(state_space.distance(tree.nodes[near_idx], q_new))
        # Sort by total cost from root so the earliest collision-free neighbor is optimal.
        for c in sorted(
            (n for n in candidates if n != goal_idx),
            key=lambda n: tree.costs[n] + float(state_space.distance(tree.nodes[n], q_new)),
        ):
            d = float(state_space.distance(tree.nodes[c], q_new))
            if tree.costs[c] + d >= tree.costs[best_parent] + best_edge_cost - 1e-9:
                break
            if _edge_free(state_space, tree.nodes[c], q_new, edge_step, stats):
                best_parent, best_edge_cost = c, d
                break

        # If q_new landed directly on q_goal and goal is already in tree, try rewiring instead of duplicating.
        if goal_idx is not None and float(state_space.distance(q_new, q_goal)) <= 1e-9:
            if tree.costs[best_parent] + best_edge_cost < tree.costs[goal_idx] - 1e-9:
                old_parent = tree.parents[goal_idx]
                tree.rewire(goal_idx, best_parent, best_edge_cost)
                _emit(
                    on_event,
                    "rewire",
                    q_child=q_goal,
                    q_old_parent=tree.nodes[old_parent],
                    q_new_parent=tree.nodes[best_parent],
                )
            continue

        new_idx = tree.add(q_new, best_parent, best_edge_cost)
        _emit(on_event, "extend", q_from=tree.nodes[best_parent], q_to=q_new, tree="start")

        for nb in candidates:
            if nb in (best_parent, goal_idx):
                continue
            d = float(state_space.distance(q_new, tree.nodes[nb]))
            if tree.costs[new_idx] + d < tree.costs[nb] - 1e-9 and _edge_free(
                state_space, q_new, tree.nodes[nb], edge_step, stats
            ):
                old_parent = tree.parents[nb]
                tree.rewire(nb, new_idx, d)
                _emit(
                    on_event,
                    "rewire",
                    q_child=tree.nodes[nb],
                    q_old_parent=tree.nodes[old_parent],
                    q_new_parent=q_new,
                )

        d_goal = float(state_space.distance(q_new, q_goal))
        if d_goal <= 1e-9 and goal_idx is None:
            goal_idx = new_idx
            first_found_iter = it
            _emit(on_event, "connect", q_from=tree.nodes[best_parent], q_to=q_goal)
        elif d_goal <= step and (
            goal_idx is None or tree.costs[new_idx] + d_goal < tree.costs[goal_idx] - 1e-9
        ):
            if _edge_free(state_space, q_new, q_goal, edge_step, stats):
                if goal_idx is None:
                    goal_idx = tree.add(q_goal, new_idx, d_goal)
                    first_found_iter = it
                    _emit(on_event, "connect", q_from=q_new, q_to=q_goal)
                else:
                    old_parent = tree.parents[goal_idx]
                    tree.rewire(goal_idx, new_idx, d_goal)
                    _emit(
                        on_event,
                        "rewire",
                        q_child=q_goal,
                        q_old_parent=tree.nodes[old_parent],
                        q_new_parent=q_new,
                    )

    _record(stats["iterations"])
    stats.update(nodes=len(tree.nodes), planning_time=time.perf_counter() - t0)
    if history is not None:
        stats["history"] = history
    return (tree.path_to(goal_idx) if goal_idx is not None else None), stats


def _astar(nodes: List[np.ndarray], adj: Dict[int, Dict[int, float]], goal: np.ndarray) -> Optional[List[int]]:
    """Shortest node index path from 0 (start) to 1 (goal) in the PRM roadmap."""
    g_cost = {0: 0.0}
    came_from: Dict[int, int] = {}
    heap: List[Tuple[float, int]] = [(euclidean_distance(nodes[0], goal), 0)]

    while heap:
        _, cur = heapq.heappop(heap)
        if cur == 1:
            path = [1]
            while path[-1] != 0:
                path.append(came_from[path[-1]])
            path.reverse()
            return path
        for nb, w in adj.get(cur, {}).items():
            cand = g_cost[cur] + w
            if cand < g_cost.get(nb, float("inf")):
                g_cost[nb] = cand
                came_from[nb] = cur
                heapq.heappush(heap, (cand + euclidean_distance(nodes[nb], goal), nb))
    return None


def prm(
    state_space,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    *,
    n_samples: int = 150,
    k_neighbors: int = 12,
    max_connect_dist: Optional[float] = None,
    edge_step: float = 0.1,
    max_iters: int = 1500,
    timeout: float = 5.0,
    seed: Optional[int] = None,
    on_event: Optional[EventCallback] = None,
) -> Tuple[Optional[List[np.ndarray]], Dict[str, Any]]:
    """Lazy PRM: sample collision-free milestones and only check edges along A* candidates."""
    t0 = time.perf_counter()
    rng = np.random.default_rng(seed)
    stats = _make_stats()
    connect_dist = (0.5 * _space_extent(state_space)) if max_connect_dist is None else float(max_connect_dist)

    if not _is_valid(state_space, q_start, stats) or not _is_valid(state_space, q_goal, stats):
        stats["planning_time"] = time.perf_counter() - t0
        return None, stats

    nodes: List[np.ndarray] = [q_start.copy(), q_goal.copy()]
    adj: Dict[int, Dict[int, float]] = {0: {}, 1: {}}
    valid_edges, blocked_edges = set(), set()

    def _grow_roadmap(target_new: int) -> bool:
        added = 0
        while added < target_new and stats["iterations"] < max_iters and time.perf_counter() - t0 < timeout:
            stats["iterations"] += 1
            q = state_space.sample_uniform(rng)
            _emit(on_event, "sample", q=q, iteration=stats["iterations"])
            if _is_valid(state_space, q, stats) and not any(np.allclose(q, n, atol=1e-6) for n in nodes):
                idx = len(nodes)
                nodes.append(q)
                adj[idx] = {}
                added += 1
                _emit(on_event, "extend", q_from=q, q_to=q, tree="roadmap")

        pts = np.asarray(nodes)
        # Connect nearest neighbors lazily: defer collision checking until A* picks an edge.
        for i in range(len(nodes)):
            dists = np.linalg.norm(pts - pts[i], axis=1)
            links = 0
            for j in np.argsort(dists)[1:]:
                j = int(j)
                d = float(dists[j])
                if d > connect_dist:
                    break
                ek = (min(i, j), max(i, j))
                if ek not in blocked_edges:
                    adj[i][j] = d
                    adj[j][i] = d
                    links += 1
                    if links >= k_neighbors:
                        break
        return added > 0

    _grow_roadmap(n_samples)
    while time.perf_counter() - t0 < timeout:
        cand = _astar(nodes, adj, q_goal)
        if cand is None:
            if not _grow_roadmap(100):
                break
            continue

        for u, v in zip(cand[:-1], cand[1:]):
            ek = (min(u, v), max(u, v))
            if ek in valid_edges:
                continue
            if _edge_free(state_space, nodes[u], nodes[v], edge_step, stats):
                valid_edges.add(ek)
            else:
                blocked_edges.add(ek)
                adj[u].pop(v, None)
                adj[v].pop(u, None)
                break
        else:
            _emit(on_event, "connect", q_from=nodes[cand[-2]], q_to=q_goal)
            stats.update(nodes=len(nodes), planning_time=time.perf_counter() - t0)
            return [nodes[i].copy() for i in cand], stats

    stats.update(nodes=len(nodes), planning_time=time.perf_counter() - t0)
    return None, stats


SCRATCH_PLANNERS: Dict[str, Callable[..., Tuple[Optional[List[np.ndarray]], Dict[str, Any]]]] = {
    "RRT": rrt,
    "RRT-Connect": rrt_connect,
    "RRT*": rrt_star,
    "PRM": prm,
}


class ScratchPlanner:
    """Thin object wrapper around the from-scratch planners matching OMPLPlanner.plan()."""

    def __init__(
        self,
        state_space,
        algorithm: str = "RRT-Connect",
        step_size: Optional[float] = None,
        edge_step: float = 0.1,
        seed: Optional[int] = None,
        on_event: Optional[EventCallback] = None,
        max_iters: Optional[int] = None,
    ):
        if algorithm not in SCRATCH_PLANNERS:
            raise ValueError(f"Unknown planner {algorithm!r}. Available: {list(SCRATCH_PLANNERS)}")
        self.state_space = state_space
        self.algorithm = algorithm
        self.step_size = step_size
        self.edge_step = edge_step
        self.seed = seed
        self.on_event = on_event
        self.max_iters = max_iters
        self.last_stats: Dict[str, Any] = _make_stats()
        self.collision_checks: int = 0

    @property
    def name(self) -> str:
        return self.algorithm

    def plan(self, q_start: np.ndarray, q_goal: np.ndarray, timeout: float = 5.0) -> Optional[List[np.ndarray]]:
        kwargs: Dict[str, Any] = {
            "edge_step": self.edge_step,
            "timeout": timeout,
            "seed": self.seed,
            "on_event": self.on_event,
        }
        if self.step_size is not None and self.algorithm != "PRM":
            kwargs["step_size"] = self.step_size
        if self.max_iters is not None:
            kwargs["max_iters"] = self.max_iters

        path, stats = SCRATCH_PLANNERS[self.algorithm](self.state_space, q_start, q_goal, **kwargs)
        self.last_stats = stats
        self.collision_checks = int(stats["collision_checks"])
        return path
