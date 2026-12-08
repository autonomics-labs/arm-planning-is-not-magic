#!/usr/bin/env python3
"""
Export golden JSON fixtures from the Python teaching core into ``web/fixtures/``.

Python remains the single source of truth. The TypeScript port in ``web/`` runs
``vitest`` against these fixtures, and CI runs ``python tools/export_fixtures.py --check``
to fail on any drift between Python and the committed JSON files.

Usage:
    python tools/export_fixtures.py             # write JSON fixtures to web/fixtures/
    python tools/export_fixtures.py --check     # exit non-zero if missing or stale
                                                # (floats compared to 1e-9, see check_all)
"""

import argparse
import importlib.util
import json
import math
import sys
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import ruckig
import toppra as ta
import toppra.algorithm as algo
import toppra.constraint as constraint

# Ensure repository root is importable when invoked as `python tools/export_fixtures.py`.
ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import core.path_smoothing as path_smoothing  # noqa: E402
import planners.scratch as scratch  # noqa: E402
from core.collision_manager import Box, Cylinder, Sphere, segment_segment_distance  # noqa: E402
from core.kinematics.ur_kinematics import URKinematics  # noqa: E402
from core.kinematics.urdf_kinematics import URDFKinematics  # noqa: E402
from core.state_space import JointStateSpace  # noqa: E402

DEFAULT_OUT_DIR = ROOT / "web" / "fixtures"
SCHEMA_VERSION = 1


# ---------------------------------------------------------------------------
# Shared PRNG contract: mulberry32 (bit-for-bit identical in Python and TS)
# ---------------------------------------------------------------------------


class Mulberry32:
    """32-bit PRNG matching TypeScript's ``Math.imul`` mulberry32 bit-for-bit."""

    def __init__(self, seed: int = 0) -> None:
        self.state: int = int(seed) & 0xFFFFFFFF

    def next_uint32(self) -> int:
        """Return the next unsigned 32-bit integer in ``[0, 2**32 - 1]``."""
        self.state = (self.state + 0x6D2B79F5) & 0xFFFFFFFF
        t = self.state
        t = ((t ^ (t >> 15)) * (t | 1)) & 0xFFFFFFFF
        t = (t ^ ((t + (((t ^ (t >> 7)) * (t | 61)) & 0xFFFFFFFF)) & 0xFFFFFFFF)) & 0xFFFFFFFF
        return (t ^ (t >> 14)) & 0xFFFFFFFF

    def random(self) -> float:
        """Return a uniform float64 in ``[0, 1)``."""
        return self.next_uint32() / 4294967296.0

    def uniform(self, low: Any, high: Any) -> np.ndarray:
        """Element-wise uniform draw over ``[low, high)``, matching NumPy's call site."""
        lo = np.asarray(low, dtype=float)
        hi = np.asarray(high, dtype=float)
        vals = [float(a + (b - a) * self.random()) for a, b in zip(lo.flat, hi.flat)]
        return np.array(vals, dtype=float).reshape(lo.shape)


@contextmanager
def _use_mulberry32_in_scratch():
    """Temporarily drive ``planners.scratch`` with ``Mulberry32(seed)`` instead of PCG64."""
    original = scratch.np.random.default_rng
    scratch.np.random.default_rng = lambda seed=0: Mulberry32(0 if seed is None else seed)
    try:
        yield
    finally:
        scratch.np.random.default_rng = original


@contextmanager
def _use_mulberry32_in_smoothing(seed: int):
    """Drive ``core.path_smoothing.shortcut_smoothing`` randint calls with ``Mulberry32(seed)``."""
    rng = Mulberry32(seed)
    original_randint = path_smoothing.np.random.randint

    def _randint(low: int, high: int) -> int:
        span = int(high) - int(low)
        return int(low) + int(rng.random() * span)

    path_smoothing.np.random.randint = _randint
    try:
        yield rng
    finally:
        path_smoothing.np.random.randint = original_randint


# ---------------------------------------------------------------------------
# Chapter 01 planar 2-link arm (implements core.robot_model.RobotModel)
# ---------------------------------------------------------------------------


def point_to_segment_distance_2d(
    point: Sequence[float], start: Sequence[float], end: Sequence[float]
) -> float:
    """Euclidean distance from a 2D point to segment ``start -> end``."""
    px, py = float(point[0]), float(point[1])
    ax, ay = float(start[0]), float(start[1])
    bx, by = float(end[0]), float(end[1])
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    t = 0.0 if denom == 0.0 else min(max(((px - ax) * dx + (py - ay) * dy) / denom, 0.0), 1.0)
    cx, cy = ax + t * dx, ay + t * dy
    return math.hypot(px - cx, py - cy)


class Planar2LinkRobot:
    """2-DOF planar arm (``l1=1.0, l2=0.8``) matching Chapter 01 and ``make_figures.py``."""

    def __init__(
        self,
        obstacles: Sequence[Dict[str, float]],
        l1: float = 1.0,
        l2: float = 0.8,
    ) -> None:
        self.l1 = float(l1)
        self.l2 = float(l2)
        self.obstacles = [
            (float(obs["cx"]), float(obs["cy"]), float(obs["radius"])) for obs in obstacles
        ]
        self._lower = np.array([-math.pi, -math.pi], dtype=float)
        self._upper = np.array([math.pi, math.pi], dtype=float)

    @property
    def name(self) -> str:
        return "Planar2Link"

    def dof(self) -> int:
        return 2

    def joint_limits(self) -> Tuple[np.ndarray, np.ndarray]:
        return self._lower.copy(), self._upper.copy()

    def link_points(self, q: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        t1, t2 = float(q[0]), float(q[1])
        elbow = np.array([self.l1 * math.cos(t1), self.l1 * math.sin(t1)], dtype=float)
        ee = elbow + np.array(
            [self.l2 * math.cos(t1 + t2), self.l2 * math.sin(t1 + t2)], dtype=float
        )
        return elbow, ee

    def fk(self, q: Sequence[float]) -> np.ndarray:
        _, ee = self.link_points(q)
        transform = np.eye(4, dtype=float)
        transform[0, 3], transform[1, 3] = ee[0], ee[1]
        return transform

    def link_positions(self, q: Sequence[float]) -> np.ndarray:
        elbow, ee = self.link_points(q)
        return np.array(
            [[0.0, 0.0, 0.0], [elbow[0], elbow[1], 0.0], [ee[0], ee[1], 0.0]], dtype=float
        )

    def in_collision(self, q: Sequence[float]) -> bool:
        elbow, ee = self.link_points(q)
        origin = (0.0, 0.0)
        for cx, cy, radius in self.obstacles:
            center = (cx, cy)
            if (
                point_to_segment_distance_2d(center, origin, elbow) <= radius
                or point_to_segment_distance_2d(center, elbow, ee) <= radius
            ):
                return True
        return False

    def tip_in_collision(self, q: Sequence[float]) -> bool:
        _, ee = self.link_points(q)
        return any(
            math.hypot(float(ee[0]) - cx, float(ee[1]) - cy) <= radius
            for cx, cy, radius in self.obstacles
        )

    def distance(self, q1: np.ndarray, q2: np.ndarray) -> float:
        # The TS port's own arithmetic (web/src/core/planners.ts, distance). Not np.linalg.norm:
        # for a 1-D array that calls BLAS ddot, which fuses the multiply-add on some CPUs
        # (OpenBLAS on linux/arm64), so the seeded planner traces would fork per platform.
        dx = float(q2[0]) - float(q1[0])
        dy = float(q2[1]) - float(q1[1])
        return math.sqrt(dx * dx + dy * dy)


# ---------------------------------------------------------------------------
# Fixture builders
# ---------------------------------------------------------------------------


def build_prng_fixture() -> Dict[str, Any]:
    """Golden outputs for ``mulberry32`` across boundary and random seeds."""
    seeds = [0, 1, 42, 1337, 0xDEADBEEF]
    sequences = []
    for seed in seeds:
        rng = Mulberry32(seed)
        uints = [rng.next_uint32() for _ in range(16)]
        floats = [u / 4294967296.0 for u in uints]
        sequences.append({"seed": seed, "uint32": uints, "float64": floats})

    uniform_rng = Mulberry32(42)
    lower, upper = [-math.pi, -math.pi], [math.pi, math.pi]
    samples = [uniform_rng.uniform(lower, upper).tolist() for _ in range(10)]
    return {
        "schema_version": SCHEMA_VERSION,
        "algorithm": "mulberry32",
        "spec": (
            "state=(state+0x6d2b79f5)>>>0; "
            "t=imul(state^(state>>>15),state|1); "
            "t=(t+imul(t^(t>>>7),t|61))^t; "
            "u=(t^(t>>>14))>>>0; float=u/4294967296"
        ),
        "sequences": sequences,
        "uniform_2d_pi": {
            "seed": 42,
            "lower": lower,
            "upper": upper,
            "samples": samples,
        },
    }


def cspace_scenes() -> Dict[str, Dict[str, Any]]:
    """The 2-link arm's disk scenes: obstacles, start and goal, by name.

    One source for the chapter 01/05 widgets (fixtures), tools/make_figures.py and the tests.
    """
    return {
        "single_disk": {
            "obstacles": [{"cx": 1.2, "cy": 0.5, "radius": 0.3}],
            "q_start": [-0.4, 0.6],
            "q_goal": [1.2, -0.5],
        },
        "two_disks": {
            "obstacles": [
                {"cx": 0.9, "cy": 0.7, "radius": 0.25},
                {"cx": -0.65, "cy": 0.8, "radius": 0.26},
            ],
            "q_start": [-0.55, 0.95],
            "q_goal": [0.85, -0.55],
        },
        "narrow_passage": {
            "obstacles": [
                {"cx": 1.25, "cy": 0.35, "radius": 0.28},
                {"cx": 1.25, "cy": -0.45, "radius": 0.28},
            ],
            "q_start": [-0.8, 0.5],
            "q_goal": [1.0, -0.6],
        },
    }


_cspace_scenes = cspace_scenes  # old private name (tools/make_figures.py imported it)


def build_kinematics_2link_fixture() -> Dict[str, Any]:
    """2-link FK samples and link-based vs tip-only C-space grids."""
    l1, l2 = 1.0, 0.8
    robot_free = Planar2LinkRobot([], l1=l1, l2=l2)
    rng = Mulberry32(101)
    q_cases: List[List[float]] = [
        [0.0, 0.0],
        [math.pi / 2, 0.0],
        [0.0, math.pi],
        [-math.pi, math.pi / 2],
        [math.pi / 3, -2.0 * math.pi / 3],
        [-0.55, 0.95],
        [0.85, -0.55],
    ]
    for _ in range(13):
        q_cases.append(rng.uniform([-math.pi, -math.pi], [math.pi, math.pi]).tolist())

    fk_samples = []
    for q in q_cases:
        elbow, ee = robot_free.link_points(q)
        fk_samples.append({"q": q, "elbow": elbow.tolist(), "ee": ee.tolist()})

    grid_size = 41
    thetas = np.linspace(-math.pi, math.pi, grid_size).tolist()
    cspace_grids = []
    for name, spec in cspace_scenes().items():
        robot = Planar2LinkRobot(spec["obstacles"], l1=l1, l2=l2)
        link_grid: List[List[bool]] = []
        tip_grid: List[List[bool]] = []
        # Row-major: row = theta2, col = theta1 (matches np.meshgrid(thetas, thetas)).
        for t2 in thetas:
            link_row: List[bool] = []
            tip_row: List[bool] = []
            for t1 in thetas:
                q = (t1, t2)
                link_row.append(robot.in_collision(q))
                tip_row.append(robot.tip_in_collision(q))
            link_grid.append(link_row)
            tip_grid.append(tip_row)
        cspace_grids.append(
            {
                "name": name,
                "l1": l1,
                "l2": l2,
                "grid_size": grid_size,
                "row_axis": "theta2",
                "col_axis": "theta1",
                "thetas": thetas,
                "obstacles": spec["obstacles"],
                "link_collision": link_grid,
                "tip_only_collision": tip_grid,
            }
        )

    return {
        "schema_version": SCHEMA_VERSION,
        "l1": l1,
        "l2": l2,
        "fk_samples": fk_samples,
        "cspace_grids": cspace_grids,
    }


def build_collision_fixture() -> Dict[str, Any]:
    """2D segment/arm-disk cases and 3D ``core.collision_manager`` distance cases."""
    seg2d_specs = [
        ([0.0, 0.0], [1.0, 0.0], [0.5, 0.1], 0.1),       # exact tangency
        ([0.0, 0.0], [1.0, 0.0], [0.5, 0.101], 0.1),     # just clear
        ([0.0, 0.0], [1.0, 0.0], [1.4, 0.3], 0.5),       # closest to end
        ([0.0, 0.0], [1.0, 0.0], [-0.3, -0.4], 0.5),     # exact endpoint radius
        ([0.2, 0.3], [0.2, 0.3], [0.2, 0.3], 0.1),       # degenerate zero-length hit
        ([0.2, 0.3], [0.2, 0.3], [1.2, 0.3], 0.5),       # degenerate zero-length miss
        ([-1.0, -0.5], [1.5, 1.0], [0.25, 0.25], 0.2),   # interior closest point
    ]
    segment_circle_2d = []
    for start, end, center, radius in seg2d_specs:
        dist = point_to_segment_distance_2d(center, start, end)
        segment_circle_2d.append(
            {
                "start": start,
                "end": end,
                "center": center,
                "radius": radius,
                "distance": dist,
                "collides": dist <= radius,
            }
        )

    arm2d_specs = [
        ([0.0, 0.0], [0.5, 0.0], 0.1),      # link 1 hit while tip is clear
        ([0.0, 0.0], [1.4, 0.0], 0.1),      # link 2 hit while tip is clear
        ([0.0, math.pi / 2], [0.5, 0.0], 0.1),
        ([0.0, -math.pi / 2], [1.0, -0.5], 0.1),
        ([0.0, 0.0], [0.0, 1.5], 0.2),      # clear
        ([0.85, -0.55], [0.9, 0.7], 0.25),  # forearm hits disk
        ([-0.55, 0.95], [0.9, 0.7], 0.25),  # clear
    ]
    arm_circle_2d = []
    for q, center, radius in arm2d_specs:
        robot = Planar2LinkRobot([{"cx": center[0], "cy": center[1], "radius": radius}])
        arm_circle_2d.append(
            {
                "l1": 1.0,
                "l2": 0.8,
                "q": q,
                "center": center,
                "radius": radius,
                "collides": robot.in_collision(q),
            }
        )

    seg3d_specs = [
        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, -0.5, 0.25], [0.5, 0.5, 0.25]),  # skew
        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, -0.5, 0.0], [0.5, 0.5, 0.0]),    # crossing
        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.3, 0.4], [1.0, 0.3, 0.4]),     # parallel
        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0]),     # collinear
        ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),     # both zero
        ([0.5, 0.2, 0.0], [0.5, 0.2, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]),     # point vs seg
        ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 0.2, 0.0], [0.5, 0.2, 0.0]),     # seg vs point
    ]
    segment_segment_3d = [
        {
            "p1": p1,
            "q1": q1,
            "p2": p2,
            "q2": q2,
            "distance": segment_segment_distance(p1, q1, p2, q2),
        }
        for p1, q1, p2, q2 in seg3d_specs
    ]

    shape_specs: List[Tuple[str, Any, Dict[str, Any], List[float], List[float], float]] = [
        (
            "sphere",
            Sphere([0.5, 0.0, 0.0], 0.2),
            {"center": [0.5, 0.0, 0.0], "radius": 0.2},
            [0.0, 0.25, 0.0],
            [1.0, 0.25, 0.0],
            0.05,
        ),
        (
            "sphere",
            Sphere([0.5, 0.0, 0.0], 0.2),
            {"center": [0.5, 0.0, 0.0], "radius": 0.2},
            [0.0, 0.26, 0.0],
            [1.0, 0.26, 0.0],
            0.05,
        ),
        (
            "box",
            Box([0.4, 0.0, 0.4], [0.2, 0.2, 0.4]),
            {"center": [0.4, 0.0, 0.4], "size": [0.2, 0.2, 0.4]},
            [0.1, -0.3, 0.4],
            [0.6, 0.3, 0.4],
            0.05,
        ),
        (
            "box",
            Box([0.4, 0.0, 0.4], [0.2, 0.2, 0.4]),
            {"center": [0.4, 0.0, 0.4], "size": [0.2, 0.2, 0.4]},
            [0.6, -0.4, 0.4],
            [0.6, 0.4, 0.4],
            0.05,
        ),
        (
            "cylinder",
            Cylinder([0.0, 0.3, 0.3], radius=0.1, height=0.4),
            {"center": [0.0, 0.3, 0.3], "radius": 0.1, "height": 0.4},
            [-0.4, 0.3, 0.35],
            [0.4, 0.3, 0.35],
            0.05,
        ),
        (
            "cylinder",
            Cylinder([0.0, 0.3, 0.3], radius=0.1, height=0.4),
            {"center": [0.0, 0.3, 0.3], "radius": 0.1, "height": 0.4},
            [-0.4, 0.5, 0.35],
            [0.4, 0.5, 0.35],
            0.05,
        ),
    ]
    shape_segment_3d = []
    for shape_type, shape_obj, shape_dict, p1, p2, cap_r in shape_specs:
        p1_arr = np.asarray([p1], dtype=float)
        p2_arr = np.asarray([p2], dtype=float)
        dist = float(type(shape_obj).segment_distances([shape_obj], p1_arr, p2_arr)[0, 0])
        shape_segment_3d.append(
            {
                "shape_type": shape_type,
                "shape": shape_dict,
                "p1": p1,
                "p2": p2,
                "capsule_radius": cap_r,
                "distance": dist,
                "collides": dist <= cap_r,
            }
        )

    return {
        "schema_version": SCHEMA_VERSION,
        "segment_circle_2d": segment_circle_2d,
        "arm_circle_2d": arm_circle_2d,
        "segment_segment_3d": segment_segment_3d,
        "shape_segment_3d": shape_segment_3d,
    }


def _serialize_event(kind: str, data: Dict[str, Any]) -> Dict[str, Any]:
    event: Dict[str, Any] = {"kind": kind}
    for key, val in data.items():
        if isinstance(val, np.ndarray):
            event[key] = val.tolist()
        elif isinstance(val, (np.floating, float)):
            event[key] = float(val)
        elif isinstance(val, (np.integer, int)):
            event[key] = int(val)
        else:
            event[key] = val
    return event


def _run_planner_trace(
    name: str,
    scene_name: str,
    scene_spec: Dict[str, Any],
    algorithm: str,
    seed: int,
    params: Dict[str, Any],
) -> Dict[str, Any]:
    robot = Planar2LinkRobot(scene_spec["obstacles"], l1=1.0, l2=0.8)
    space = JointStateSpace(robot)
    q_start = np.array(scene_spec["q_start"], dtype=float)
    q_goal = np.array(scene_spec["q_goal"], dtype=float)
    events: List[Dict[str, Any]] = []

    def on_event(kind: str, data: Dict[str, Any]) -> None:
        events.append(_serialize_event(kind, data))

    planner_fn = scratch.SCRATCH_PLANNERS[algorithm]
    with _use_mulberry32_in_scratch():
        path, stats = planner_fn(
            space,
            q_start,
            q_goal,
            timeout=30.0,
            seed=seed,
            on_event=on_event,
            **params,
        )

    return {
        "name": name,
        "scene": scene_name,
        "algorithm": algorithm,
        "seed": seed,
        "q_start": q_start.tolist(),
        "q_goal": q_goal.tolist(),
        "params": params,
        "found": path is not None,
        "path": [q.tolist() for q in path] if path is not None else None,
        "path_length": compute_path_length_safe(path),
        "stats": {
            "iterations": int(stats["iterations"]),
            "collision_checks": int(stats["collision_checks"]),
            "nodes": int(stats["nodes"]),
        },
        "events": events,
    }


def compute_path_length_safe(path: Optional[List[np.ndarray]]) -> Optional[float]:
    return scratch.compute_path_length(path) if path is not None else None


def build_planners_2link_fixture() -> Dict[str, Any]:
    """Golden seeded planner traces on the 2-link C-space using ``Mulberry32``."""
    all_scenes = cspace_scenes()
    scenes = {k: all_scenes[k] for k in ("single_disk", "narrow_passage")}

    trace_specs = [
        (
            "single_disk_rrt_seed1",
            "single_disk",
            "RRT",
            1,
            {"step_size": 0.5, "edge_step": 0.1, "goal_bias": 0.2, "max_iters": 400},
        ),
        (
            "single_disk_rrt_seed7",
            "single_disk",
            "RRT",
            7,
            {"step_size": 0.5, "edge_step": 0.1, "goal_bias": 0.2, "max_iters": 400},
        ),
        (
            "single_disk_rrt_connect_seed1",
            "single_disk",
            "RRT-Connect",
            1,
            {"step_size": 0.5, "edge_step": 0.1, "max_iters": 400},
        ),
        (
            "single_disk_rrt_star_seed1",
            "single_disk",
            "RRT*",
            1,
            {
                "step_size": 0.5,
                "edge_step": 0.1,
                "goal_bias": 0.25,
                "rewire_radius": 0.8,
                "refine_iters": 40,
                "max_iters": 400,
            },
        ),
        (
            "single_disk_prm_seed1",
            "single_disk",
            "PRM",
            1,
            {
                "n_samples": 60,
                "k_neighbors": 10,
                "max_connect_dist": 2.0,
                "edge_step": 0.1,
                "max_iters": 400,
            },
        ),
        (
            "narrow_passage_rrt_seed1",
            "narrow_passage",
            "RRT",
            1,
            {"step_size": 0.5, "edge_step": 0.1, "goal_bias": 0.2, "max_iters": 400},
        ),
        (
            "narrow_passage_rrt_connect_seed1",
            "narrow_passage",
            "RRT-Connect",
            1,
            {"step_size": 0.5, "edge_step": 0.1, "max_iters": 400},
        ),
        (
            "narrow_passage_rrt_star_seed1",
            "narrow_passage",
            "RRT*",
            1,
            {
                "step_size": 0.5,
                "edge_step": 0.1,
                "goal_bias": 0.25,
                "rewire_radius": 0.8,
                "refine_iters": 40,
                "max_iters": 400,
            },
        ),
        (
            "narrow_passage_prm_seed1",
            "narrow_passage",
            "PRM",
            1,
            {
                "n_samples": 60,
                "k_neighbors": 10,
                "max_connect_dist": 2.0,
                "edge_step": 0.1,
                "max_iters": 400,
            },
        ),
        (
            "break_it_goal_bias_1",
            "single_disk",
            "RRT",
            1,
            {"step_size": 0.5, "edge_step": 0.1, "goal_bias": 1.0, "max_iters": 60},
        ),
    ]

    traces = [
        _run_planner_trace(name, scene_name, scenes[scene_name], algorithm, seed, params)
        for name, scene_name, algorithm, seed, params in trace_specs
    ]

    return {
        "schema_version": SCHEMA_VERSION,
        "l1": 1.0,
        "l2": 0.8,
        "lower": [-math.pi, -math.pi],
        "upper": [math.pi, math.pi],
        "rrt_star_constants": {
            "post_find_goal_bias": 0.05,
            "max_neighbors": 5,
            "tol": 1e-9,
        },
        "scenes": scenes,
        "traces": traces,
    }


TOPP_N_INTERVALS = 200
TOPP_A0, TOPP_A1 = 1.2, 0.6


class _ArcPath(ta.interpolator.AbstractGeometricPath):
    """Analytic 2-joint path ``q(s) = [A0 * s, A1 * sin(pi * s)]`` for TOPP-RA fixtures."""

    def __call__(self, s, order=0):
        s_arr = np.atleast_1d(np.asarray(s, dtype=float))
        if order == 0:
            return np.column_stack([TOPP_A0 * s_arr, TOPP_A1 * np.sin(np.pi * s_arr)])
        if order == 1:
            return np.column_stack(
                [np.full_like(s_arr, TOPP_A0), TOPP_A1 * np.pi * np.cos(np.pi * s_arr)]
            )
        if order == 2:
            return np.column_stack(
                [np.zeros_like(s_arr), -TOPP_A1 * (np.pi**2) * np.sin(np.pi * s_arr)]
            )
        raise ValueError(f"Unsupported derivative order: {order}")

    @property
    def dof(self) -> int:
        return 2

    @property
    def path_interval(self) -> np.ndarray:
        return np.array([0.0, 1.0])

    @property
    def waypoints(self):
        return None


def _mvc(path: _ArcPath, grid: np.ndarray, v: Sequence[float], a: Sequence[float]) -> List[float]:
    """Maximum feasible ``x = s_dot^2`` at each gridpoint under velocity and acceleration bounds."""
    dq, ddq = path(grid, 1), path(grid, 2)
    out: List[float] = []
    for c, d in zip(dq, ddq):
        x_v = min(((v[j] / abs(c[j])) ** 2 if abs(c[j]) > 1e-12 else math.inf) for j in range(2))

        def feasible(x: float) -> bool:
            lo, hi = -math.inf, math.inf
            for j in range(2):
                if abs(c[j]) < 1e-12:
                    if abs(d[j] * x) > a[j]:
                        return False
                    continue
                b1, b2 = (-a[j] - d[j] * x) / c[j], (a[j] - d[j] * x) / c[j]
                lo, hi = max(lo, min(b1, b2)), min(hi, max(b1, b2))
            return lo <= hi

        if feasible(x_v):
            out.append(float(x_v))
            continue
        lo_x, hi_x = 0.0, x_v
        for _ in range(200):
            mid = 0.5 * (lo_x + hi_x)
            lo_x, hi_x = (mid, hi_x) if feasible(mid) else (lo_x, mid)
        out.append(float(lo_x))
    return out


def topp_on_grid(v: Sequence[float], a: Sequence[float], intervals: int = TOPP_N_INTERVALS):
    """Real toppra (Seidel, collocation) on the widget's arc path with `intervals` uniform steps: (grid, controllable
    sets, path speed s_dot at each gridpoint). Rest to rest."""
    grid = np.linspace(0.0, 1.0, intervals + 1)
    cons = [
        constraint.JointVelocityConstraint(np.array(v)),
        constraint.JointAccelerationConstraint(
            np.array(a), discretization_scheme=constraint.DiscretizationType.Collocation
        ),
    ]
    inst = algo.TOPPRA(cons, _ArcPath(), gridpoints=grid, solver_wrapper="seidel")
    controllable = inst.compute_controllable_sets(0.0, 0.0)
    _, sd, _ = inst.compute_parameterization(0.0, 0.0)
    return grid, controllable, np.asarray(sd, dtype=float)


def motion_between_gridpoints(grid: np.ndarray, sd: np.ndarray, per_interval: int = 32):
    """Appendix A2: the motion toppra's answers describe between gridpoints, as (s, joint accelerations, the
    gridpoint each sample's interval starts at). On interval i, s_ddot is the constant u[i], so s_dot^2 is linear in
    s. Both ends of every interval are sampled: s_ddot changes at a gridpoint, so the acceleration jumps there.
    web/src/core/toppra.ts's accelerationBetweenGridpoints() computes the same."""
    path, x = _ArcPath(), np.asarray(sd, dtype=float) ** 2
    s_all, acc_all, start = [], [], []
    for i in range(len(grid) - 1):
        u = (x[i + 1] - x[i]) / (2.0 * (grid[i + 1] - grid[i]))
        s = np.linspace(grid[i], grid[i + 1], per_interval + 1)
        xs = np.maximum(x[i] + 2.0 * u * (s - grid[i]), 0.0)
        s_all.append(s)
        acc_all.append(path(s, 1) * u + path(s, 2) * xs[:, None])
        start.append(np.r_[True, np.zeros(per_interval, dtype=bool)])
    return np.concatenate(s_all), np.vstack(acc_all), np.concatenate(start)


def _topp_case(v: Sequence[float], a: Sequence[float], intervals: int = TOPP_N_INTERVALS) -> Dict[str, Any]:
    path = _ArcPath()
    grid, controllable, sd = topp_on_grid(v, a, intervals)
    ds = np.diff(grid)
    duration = float(np.sum(2.0 * ds / (sd[:-1] + sd[1:])))
    case = {
        "v_max": list(v),
        "a_max": list(a),
        "x_mvc": _mvc(path, grid, v, a),
        "x_controllable_max": [float(k[1]) for k in controllable],
        "sd": [float(x) for x in sd],
        "duration": duration,
    }
    if intervals != TOPP_N_INTERVALS:
        case["intervals"] = intervals
        _, acc, start = motion_between_gridpoints(grid, sd)
        # The LPs bound (u[i], x[i]) at gridpoint i only (collocation): there, and everywhere in between.
        case["max_acc_at_gridpoints"] = float(np.abs(acc[start]).max())
        case["max_acc_between"] = float(np.abs(acc).max())
    return case


def _scurve_case(distance: float, v: float, a: float, j: float) -> Dict[str, Any]:
    otg, inp, traj = ruckig.Ruckig(1), ruckig.InputParameter(1), ruckig.Trajectory(1)
    inp.current_position, inp.current_velocity, inp.current_acceleration = [0.0], [0.0], [0.0]
    inp.target_position, inp.target_velocity, inp.target_acceleration = [distance], [0.0], [0.0]
    inp.max_velocity, inp.max_acceleration, inp.max_jerk = [v], [a], [j]
    otg.calculate(inp, traj)
    total_time = float(traj.duration)
    samples = []
    for t in np.linspace(0.0, total_time, 41):
        pos, vel, acc = traj.at_time(float(t))
        samples.append(
            {"t": float(t), "p": float(pos[0]), "v": float(vel[0]), "a": float(acc[0])}
        )
    return {
        "distance": distance,
        "v_max": v,
        "a_max": a,
        "j_max": j,
        "duration": total_time,
        "samples": samples,
    }


def build_toppra_fixture() -> Dict[str, Any]:
    """Golden TOPP-RA phase-plane and Ruckig jerk-limited S-curve cases."""
    return {
        "schema_version": SCHEMA_VERSION,
        "path": {
            "formula": "q(s) = [1.2*s, 0.6*sin(pi*s)], s in [0, 1]",
            "a0": TOPP_A0,
            "a1": TOPP_A1,
            "grid": {"start": 0.0, "stop": 1.0, "intervals": TOPP_N_INTERVALS},
            "discretization": "collocation",
        },
        "topp_cases": [
            _topp_case(v, a)
            for v, a in [
                ([1.0, 1.0], [2.0, 2.0]),
                ([2.0, 2.0], [1.0, 1.0]),
                ([0.5, 0.5], [10.0, 10.0]),
            ]
        ],
        # Appendix A2's preset: coarse grids, where the limits hold at the gridpoints only.
        "grid_cases": [_topp_case([3.0, 3.0], [2.0, 2.0], intervals) for intervals in (8, 32)],
        "scurve_cases": [
            _scurve_case(*case)
            for case in [
                (1.2, 1.0, 2.0, 5.0),
                (0.4, 1.0, 2.0, 5.0),
                (0.05, 1.0, 2.0, 5.0),
                (1.2, 1.0, 2.0, 1e4),
                (3.0, 2.0, 1.0, 0.5),
            ]
        ],
    }


def _edge_visit_order(length: int, order: str) -> List[int]:
    if length <= 0:
        return []
    if order == "sequential":
        return list(range(length))
    if order == "bisection":
        return [0] if length == 1 else [0, length - 1, *scratch._bisect_indices(1, length - 2)]
    raise ValueError(f"Unknown edge check order: {order!r}")


def build_edge_tunnel_fixture() -> Dict[str, Any]:
    """Golden discrete vs bisection edge-check tunnelling cases (widget 3)."""
    wall_obs = [{"cx": 1.308, "cy": 0.334, "radius": 0.075}]
    clear_obs = [{"cx": -1.5, "cy": -1.0, "radius": 0.08}]
    q_start = [0.25, -0.7]
    q_goal = [0.25, 1.2]

    specs: List[Tuple[List[Dict[str, float]], List[float], List[float], float, str]] = [
        (wall_obs, q_start, q_goal, edge_step, order)
        for edge_step in (0.05, 0.1, 0.5, 1.0)
        for order in ("sequential", "bisection")
    ]
    specs.append((clear_obs, q_start, q_goal, 0.5, "sequential"))

    cases: List[Dict[str, Any]] = []
    for obstacles, qs, qg, edge_step, order in specs:
        robot = Planar2LinkRobot(obstacles, l1=1.0, l2=0.8)
        space = JointStateSpace(robot)
        samples = space.discretize(np.array(qs, dtype=float), np.array(qg, dtype=float), edge_step)
        discrete_valid = True
        checks_used = 0
        for idx in _edge_visit_order(len(samples), order):
            checks_used += 1
            if not space.is_valid(samples[idx]):
                discrete_valid = False
                break
        cases.append(
            {
                "obstacles": obstacles,
                "q_start": qs,
                "q_goal": qg,
                "edge_step": edge_step,
                "order": order,
                "discrete_valid": discrete_valid,
                "checks_used": checks_used,
                "total_samples": len(samples),
            }
        )

    return {
        "schema_version": SCHEMA_VERSION,
        "l1": 1.0,
        "l2": 0.8,
        "cases": cases,
    }


def build_ur5_ik_fixture() -> Dict[str, Any]:
    """Golden UR5 URDF FK + exact closed-form URKinematics branches (widget 6)."""
    fk = URDFKinematics()
    ik = URKinematics(fk)
    target_seeds = {
        "chapter03": [0.35, -1.1, 1.15, -1.25, -1.55, 0.2],
        "wrist_singular": [0.35, -1.1, 1.15, -1.25, 0.0, 0.2],
        "behind": [-2.4, -1.9, -1.4, 0.6, 1.2, -0.5],
    }
    targets = []
    for name, q_seed in target_seeds.items():
        pose = fk.forward_kinematics(np.asarray(q_seed, dtype=float))
        solutions = ik.inverse_kinematics(pose)
        error = max(float(np.abs(fk.forward_kinematics(q) - pose).max()) for q in solutions)
        targets.append(
            {
                "name": name,
                "q_seed": list(q_seed),
                "pose": pose.tolist(),
                "solutions": solutions.tolist(),
                "max_fk_error": error,
            }
        )
    return {
        "schema_version": SCHEMA_VERSION,
        "urdf": "robots/ur5/ur5.urdf",
        "base_link": "base_link",
        "tool_link": "ee_link",
        "joint_names": [joint.name for joint in fk.joints],
        "targets": targets,
    }


SMOOTH_STEP_SIZE = 0.05
SMOOTH_SPLINE_POINTS = 100
SMOOTH_RRT_PARAMS = {"step_size": 0.35, "edge_step": 0.05, "goal_bias": 0.05, "max_iters": 1500}


def _polyline_length(path: np.ndarray) -> float:
    if len(path) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())


def _run_smoothing_case(
    name: str,
    scene_name: str,
    scene: Dict[str, Any],
    rrt_seed: int,
    shortcut_seed: int,
    shortcut_iterations: int,
    raw_override: Optional[List[List[float]]] = None,
) -> Dict[str, Any]:
    robot = Planar2LinkRobot(scene["obstacles"])
    space = JointStateSpace(robot)

    if raw_override is not None:
        raw_path = [np.array(q, dtype=float) for q in raw_override]
    else:
        with _use_mulberry32_in_scratch():
            raw_path, _ = scratch.rrt(
                space,
                np.array(scene["q_start"], dtype=float),
                np.array(scene["q_goal"], dtype=float),
                step_size=SMOOTH_RRT_PARAMS["step_size"],
                edge_step=SMOOTH_RRT_PARAMS["edge_step"],
                goal_bias=SMOOTH_RRT_PARAMS["goal_bias"],
                max_iters=SMOOTH_RRT_PARAMS["max_iters"],
                seed=rrt_seed,
            )
        assert raw_path is not None, f"RRT failed on {name}"

    checks = [0]

    def counted_collision(q: np.ndarray) -> bool:
        checks[0] += 1
        return robot.in_collision(q)

    is_invalid = path_smoothing._validity_check(counted_collision, robot.joint_limits())

    if shortcut_iterations > 0:
        with _use_mulberry32_in_smoothing(shortcut_seed):
            shortcut_path = path_smoothing.shortcut_smoothing(
                raw_path,
                is_invalid,
                max_iterations=shortcut_iterations,
                step_size=SMOOTH_STEP_SIZE,
            )
    else:
        shortcut_path = [np.array(q, dtype=float) for q in raw_path]
    shortcut_checks = checks[0]

    spline_arr = path_smoothing.spline_smoothing(shortcut_path, num_points=SMOOTH_SPLINE_POINTS)

    checks[0] = 0
    spline_valid = bool(path_smoothing._path_is_clear(spline_arr, is_invalid, SMOOTH_STEP_SIZE))
    spline_val_checks = checks[0]

    checks[0] = 0
    final_arr = path_smoothing._fix_collisions(
        spline_arr, is_invalid, shortcut_path, SMOOTH_STEP_SIZE
    )
    fix_checks = checks[0]
    fallback_val_checks = fix_checks - spline_val_checks if not spline_valid else 0

    raw_arr = np.vstack(raw_path)
    short_arr = np.vstack(shortcut_path)

    return {
        "name": name,
        "scene": scene_name,
        "rrt_seed": rrt_seed,
        "shortcut_seed": shortcut_seed,
        "rrt_params": dict(SMOOTH_RRT_PARAMS),
        "shortcut_iterations": shortcut_iterations,
        "step_size": SMOOTH_STEP_SIZE,
        "spline_points": SMOOTH_SPLINE_POINTS,
        "raw_path": raw_arr.tolist(),
        "raw_waypoints": int(len(raw_arr)),
        "raw_length": _polyline_length(raw_arr),
        "shortcut_path": short_arr.tolist(),
        "shortcut_waypoints": int(len(short_arr)),
        "shortcut_length": _polyline_length(short_arr),
        "spline_path": spline_arr.tolist(),
        "spline_valid": spline_valid,
        "used_fallback": not spline_valid,
        "final_path": final_arr.tolist(),
        "final_points": int(len(final_arr)),
        "final_length": _polyline_length(final_arr),
        "collision_checks": {
            "shortcut": int(shortcut_checks),
            "spline_validation": int(spline_val_checks),
            "fallback_validation": int(fallback_val_checks),
            "total": int(shortcut_checks + spline_val_checks + fallback_val_checks),
        },
    }


def build_smoothing_fixture() -> Dict[str, Any]:
    """Golden shortcut + B-spline + fallback cases from ``core.path_smoothing`` (widget 4)."""
    all_scenes = cspace_scenes()
    scenes = {
        "ch06_two_disks": {
            "obstacles": [
                {"cx": 1.15, "cy": 0.75, "radius": 0.28},
                {"cx": -1.1, "cy": 0.85, "radius": 0.28},
            ],
            "q_start": [-0.5, 0.2],
            "q_goal": [1.6, 0.2],
        },
        "narrow_passage": all_scenes["narrow_passage"],
    }

    cases: List[Dict[str, Any]] = []
    for iters in (0, 1, 3, 10, 40):
        cases.append(
            _run_smoothing_case(
                f"ch06_two_disks_iter_{iters}",
                "ch06_two_disks",
                scenes["ch06_two_disks"],
                rrt_seed=1,
                shortcut_seed=42,
                shortcut_iterations=iters,
            )
        )
    for iters in (0, 5, 10, 20, 40):
        cases.append(
            _run_smoothing_case(
                f"narrow_passage_iter_{iters}",
                "narrow_passage",
                scenes["narrow_passage"],
                rrt_seed=7,
                shortcut_seed=42,
                shortcut_iterations=iters,
            )
        )
    cases.append(
        _run_smoothing_case(
            "ch06_two_disks_quadratic_3wp",
            "ch06_two_disks",
            scenes["ch06_two_disks"],
            rrt_seed=17,
            shortcut_seed=42,
            shortcut_iterations=80,
        )
    )
    cases.append(
        _run_smoothing_case(
            "direct_2wp_linear",
            "ch06_two_disks",
            scenes["ch06_two_disks"],
            rrt_seed=1,
            shortcut_seed=42,
            shortcut_iterations=0,
            raw_override=[[-0.5, 0.2], [-0.2, -0.4]],
        )
    )

    return {
        "schema_version": SCHEMA_VERSION,
        "l1": 1.0,
        "l2": 0.8,
        "lower": [-math.pi, -math.pi],
        "upper": [math.pi, math.pi],
        "step_size": SMOOTH_STEP_SIZE,
        "spline_points": SMOOTH_SPLINE_POINTS,
        "scenes": scenes,
        "cases": cases,
    }


def _ur5_elbow_plane(fk: URDFKinematics, theta1: float, theta2: float):
    """The UR5's elbow plane as a planar 2-link arm, read off the real URDF chain (no hand-written formula).

    The shoulder-lift and elbow axes are parallel, so with the base at q1 = 0 and the wrists at 0 the wrist_1
    origin moves in the x-z plane. A positive turn about those axes (+y) moves +x towards -z, so the planar
    angles are theta1 = -q[1] and theta2 = -q[2]. Returns the wrist_1 position in the plane (relative to the
    shoulder-lift axis) and the 2x2 Jacobian: chapter 02's geometric Jacobian, z_i x (p - o_i), for those two
    joints at the wrist_1 origin, projected onto (x, z) and with the angle sign applied.
    """
    q = np.zeros(6)
    q[1], q[2] = -theta1, -theta2
    frames = fk.link_transforms(q)
    point = frames["wrist_1_link"][:3, 3]
    columns = []
    for index, link in ((1, "upper_arm_link"), (2, "forearm_link")):
        axis = frames[link][:3, :3] @ np.asarray(fk.joints[index].axis, dtype=float)
        columns.append(-np.cross(axis, point - frames[link][:3, 3])[[0, 2]])
    position = (point - frames["upper_arm_link"][:3, 3])[[0, 2]]
    return position, np.column_stack(columns)


def build_jacobian_2link_fixture() -> Dict[str, Any]:
    """Golden velocity kinematics of the UR5's elbow plane for <jacobian-ellipse> (chapter 02): the Jacobian from
    the real URDF chain, then NumPy's SVD, Yoshikawa w and Damped Least Squares (``np.linalg.solve``)."""
    fk = URDFKinematics()
    l1 = float(fk.joints[2].xyz[2])     # shoulder-lift axis to elbow axis, along the upper arm
    l2 = float(fk.joints[3].xyz[2])     # elbow axis to wrist_1 axis, along the forearm
    rng = np.random.default_rng(2)
    poses = [(0.6, 1.2), (0.0, 0.0), (0.3, np.pi), (-1.0, 1e-3), (2.0, -0.7)]
    poses += [tuple(x) for x in rng.uniform(-np.pi, np.pi, (20, 2))]
    arm = Planar2LinkRobot([], l1=l1, l2=l2)                # chapter 01's 2-link forward kinematics
    cases = []
    for theta1, theta2 in poses:
        position, J = _ur5_elbow_plane(fk, theta1, theta2)
        planar = arm.link_points((theta1, theta2))[1]
        # The URDF chain must BE this 2-link arm. Only to 1e-6 m, not to rounding: the URDF writes the shoulder
        # pitch as 1.5707963 (7 decimals), which tilts the plane by 2.7e-8 rad, about 2e-8 m at full reach.
        if not np.allclose(position, planar, atol=1e-6, rtol=0):
            raise AssertionError(f"UR5 elbow plane is not the {l1}/{l2} m 2-link arm at {theta1, theta2}")
        U, sigma, _ = np.linalg.svd(J)
        v = 0.1 * planar / np.linalg.norm(planar)                    # 0.1 m/s straight out from the base
        dls = {str(lam): (J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(2), v)).tolist() for lam in (0.02, 0.1)}
        cases.append({
            "q": [float(theta1), float(theta2)],
            "J": J.tolist(),
            "s": sigma.tolist(),
            "u1_angle_mod_pi": float(np.arctan2(U[1, 0], U[0, 0]) % np.pi),
            "w": float(np.sqrt(abs(np.linalg.det(J @ J.T)))),
            "v": v.tolist(),
            "dls": dls,
        })
    return {
        "schema_version": SCHEMA_VERSION,
        "urdf": "robots/ur5/ur5.urdf",
        "plane": "shoulder_lift + elbow, tool point = wrist_1_link origin, angles theta = -q",
        "l1": l1,
        "l2": l2,
        "cases": cases,
    }


# ---------------------------------------------------------------------------
# <tracking-controller>: demos/10_tracking_controller.py, joint 1
# ---------------------------------------------------------------------------

TRACKING_KNOT_EVERY = 10  # reference samples between Hermite knots (10 ms): the widget ships knots, not 2050 samples


def hermite_resample(knot_index: np.ndarray, q: np.ndarray, qd: np.ndarray, h: float, n: int) -> np.ndarray:
    """Cubic Hermite through (q, qd) at sample indices `knot_index`, evaluated at samples 0..n-1 spaced `h` s.

    web/src/core/tracking.ts does the same, operation for operation, so both sides simulate the same reference.
    """
    out = np.empty(n)
    for k in range(len(knot_index) - 1):
        i0, i1 = int(knot_index[k]), int(knot_index[k + 1])
        span = (i1 - i0) * h
        for i in range(i0, i1 + 1):
            u = (i - i0) / (i1 - i0)
            u2, u3 = u * u, u * u * u
            out[i] = ((2 * u3 - 3 * u2 + 1) * q[k] + (u3 - 2 * u2 + u) * span * qd[k]
                      + (-2 * u3 + 3 * u2) * q[k + 1] + (u3 - u2) * span * qd[k + 1])
    return out


def build_tracking_controller_fixture() -> Dict[str, Any]:
    """Golden runs of demo 10's controller for joint 1, the joint with the largest error in every case.

    The widget can't run TOPP-RA's spline, so it rebuilds demo 10's planned joint-1 motion from Hermite knots
    every 10 ms. The golden runs use the demo's own `what_the_controller_receives` and `simulate` on that rebuilt
    reference. Each case also records what the demo prints on its exact reference; the builder checks that they agree.
    """
    spec = importlib.util.spec_from_file_location("demo10", ROOT / "demos" / "10_tracking_controller.py")
    demo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(demo)
    t, q_plan = demo.planned_trajectory()
    n, duration = len(t), float(t[-1])
    assert np.array_equal(t, np.linspace(0.0, duration, n)), "the widget rebuilds t as linspace(0, duration, n)"
    h = duration / (n - 1)
    q_exact = q_plan[:, 0]
    knots = np.unique(np.append(np.arange(0, n, TRACKING_KNOT_EVERY), n - 1))
    q_knot, qd_knot = q_exact[knots], np.gradient(q_exact, t)[knots]
    q_ref = hermite_resample(knots, q_knot, qd_knot, h, n)
    gap = float(np.abs(q_ref - q_exact).max())
    assert gap < 2e-5, f"Hermite reference is {gap:.2g} rad off demo 10's plan"  # 0.001 deg

    def run(q_joint, case):
        omega, damping = demo.OMEGA, demo.DAMPING
        demo.OMEGA, demo.DAMPING = case["omega"], case["damping"]  # simulate() reads them for its gains
        try:
            q6 = np.repeat(q_joint[:, None], 6, axis=1)  # demo code is per joint; column 0 is joint 1
            received = demo.what_the_controller_receives(t, q6, case["waypoint_dt"], case["latency"])
            actual = demo.simulate(*received, case["feedforward"], case["model_error"])[:, 0]
        finally:
            demo.OMEGA, demo.DAMPING = omega, damping
        return np.degrees(np.abs(actual - q_joint))

    base = dict(feedforward=True, model_error=0.1, waypoint_dt=0.0, latency=0.0, omega=demo.OMEGA,
                damping=demo.DAMPING)
    cases = []
    for name, changes in [
        ("baseline", {}),
        ("no_feedforward", {"feedforward": False}),
        ("waypoint_dt_0.2", {"waypoint_dt": 0.2}),
        ("waypoint_dt_0.05", {"waypoint_dt": 0.05}),
        ("latency_0.03", {"latency": 0.03}),
        ("perfect_model", {"model_error": 0.0}),
        ("soft_gains_heavier_model", {"omega": 8.0, "damping": 0.4, "model_error": -0.25, "latency": 0.015,
                                      "waypoint_dt": 0.1}),
    ]:
        case = {**base, **changes}
        error = run(q_ref, case)
        demo_error = run(q_exact, case)
        assert abs(error.max() - demo_error.max()) < 2e-3, (name, error.max(), demo_error.max())
        cases.append({
            "name": name, **case,
            "max_error_deg": float(error.max()),
            "rms_error_deg": float(np.sqrt(np.mean(error**2))),
            "demo_max_error_deg": float(demo_error.max()),
            "error_deg_at_knots": [float(e) for e in error[knots]],
        })
    return {
        "schema_version": SCHEMA_VERSION,
        "source": "demos/10_tracking_controller.py, joint 1 (inertia 2.0 kg m^2, friction 1.0 N m s/rad)",
        "dt": demo.DT,
        "inertia": float(demo.INERTIA[0]),
        "friction": float(demo.FRICTION[0]),
        "reference": {
            "duration": duration,
            "samples": n,
            "knot_index": [int(i) for i in knots],
            "q": [float(v) for v in q_knot],
            "qd": [float(v) for v in qd_knot],
            "peak_velocity": float(np.abs(np.gradient(q_exact, t)).max()),
            "max_gap_to_demo_rad": gap,
        },
        "cases": cases,
    }


# ---------------------------------------------------------------------------
# <trajectory-scrubber>: demos/07_plan_and_time.py's timing, on toppra.json's 2-link arc (chapter 07)
# ---------------------------------------------------------------------------

SCRUBBER_WAYPOINTS = (10, 20, 80)
SCRUBBER_DT = 0.02  # s between stored samples: fine enough to show every stop of the 80-waypoint staircase


def uniform_scaling_duration(v_max: float, a_max: float, samples: int = 4001) -> float:
    """Chapter 07 section 5's "just scale the speed": a rest-to-rest cubic timing s = 3 tau^2 - 2 tau^3 (tau = t/T)
    along the arc, stretched to the shortest T at which every joint keeps |qd| <= v_max and |qdd| <= a_max.
    web/src/widgets/trajectory-scrubber.ts computes the same, on the same grid."""
    tau = np.linspace(0.0, 1.0, samples)
    s = 3 * tau**2 - 2 * tau**3
    sd, sdd = 6 * tau - 6 * tau**2, 6 - 12 * tau                    # ds/dtau, d2s/dtau2 (for T = 1)
    dq = np.column_stack([np.full_like(s, TOPP_A0), TOPP_A1 * np.pi * np.cos(np.pi * s)])
    ddq = np.column_stack([np.zeros_like(s), -TOPP_A1 * np.pi**2 * np.sin(np.pi * s)])
    qd, qdd = dq * sd[:, None], ddq * (sd**2)[:, None] + dq * sdd[:, None]
    return float(max(np.abs(qd).max() / v_max, np.sqrt(np.abs(qdd).max() / a_max)))


def build_trajectory_scrubber_fixture() -> Dict[str, Any]:
    """The same arc, timed three ways, for chapter 07's widget: one curve and a stop at every waypoint by the
    ToppraTimeParameterizer that demos/07_plan_and_time.py uses (its default limits; ``--mode``), and uniform speed
    scaling. Each timing is stored as the path parameter s = q1 / A0 sampled every SCRUBBER_DT seconds (q1 is linear
    in s, so the spline through the waypoints keeps it exact); the widget draws q(s) from the arc's formula."""
    from parameterization.toppra_parameterization import ToppraTimeParameterizer

    v_max, a_max = 1.0, 2.0                                            # demos/07_plan_and_time.py's defaults

    def timed(n: int, mode: str) -> Dict[str, Any]:
        s = np.linspace(0.0, 1.0, n)
        path = np.column_stack([TOPP_A0 * s, TOPP_A1 * np.sin(np.pi * s)])
        t, q = ToppraTimeParameterizer(np.full(2, v_max), np.full(2, a_max), n_samples=2000, mode=mode).compute(path)
        grid = np.arange(0.0, t[-1], SCRUBBER_DT)
        return {"duration": round(float(t[-1]), 4),
                "s": [round(float(v), 3) for v in np.append(np.interp(grid, t, q[:, 0] / TOPP_A0), 1.0)]}

    one = {n: timed(n, "smooth") for n in SCRUBBER_WAYPOINTS}
    return {
        "schema_version": SCHEMA_VERSION,
        "source": "ToppraTimeParameterizer as demos/07_plan_and_time.py uses it (v_max 1 rad/s, a_max 2 rad/s^2)",
        "path": {"formula": "q(s) = [1.2*s, 0.6*sin(pi*s)], s in [0, 1]", "a0": TOPP_A0, "a1": TOPP_A1},
        "v_max": v_max,
        "a_max": a_max,
        "dt": SCRUBBER_DT,
        "waypoints": list(SCRUBBER_WAYPOINTS),
        # One curve hardly depends on the waypoint count (the claim the widget makes): one series, every duration.
        "one_curve": {"durations": {str(n): one[n]["duration"] for n in SCRUBBER_WAYPOINTS}, "s": one[20]["s"]},
        "stop_at_waypoints": {str(n): timed(n, "stop_at_waypoints") for n in SCRUBBER_WAYPOINTS},
        "uniform": {"duration": round(uniform_scaling_duration(v_max, a_max), 4)},
    }


# ---------------------------------------------------------------------------
# <ruckig-vs-toppra>: demos/09_toppra_vs_ruckig.py, joint 4 (its largest move) (chapter 09)
# ---------------------------------------------------------------------------

RVT_JOINT = 3          # joint 4 of demo 09's PATH: the largest move (-0.7 rad)
RVT_DT = 0.01          # s between the stored TOPP-RA samples
RVT_J_MAX = (1.0, 5.0, 1000.0)   # demo 09's default (5) and its two Break-its (docs/09: --j-max 1 and 1000)


def build_ruckig_vs_toppra_fixture() -> Dict[str, Any]:
    """Demo 09's three timings of its 3-waypoint path, with its default limits: TOPP-RA as one curve (joint 4's
    velocity and acceleration, exact from the parameterizer, every RVT_DT), TOPP-RA stopping at q_mid, and this
    repo's Ruckig wrapper for each j_max in RVT_J_MAX. The widget recomputes Ruckig itself (one scurve() per straight
    segment, as the wrapper does) and is tested against these durations."""
    from parameterization.ruckig_parameterization import RuckigTimeParameterizer
    from parameterization.toppra_parameterization import ToppraTimeParameterizer

    spec = importlib.util.spec_from_file_location("demo09", ROOT / "demos" / "09_toppra_vs_ruckig.py")
    demo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(demo)
    path = [np.asarray(q, dtype=float) for q in demo.PATH]
    v_max, a_max = np.full(6, 1.0), np.full(6, 2.0)                      # demo 09's v_max and --a-max default

    t, q, qd, qdd = ToppraTimeParameterizer(v_max, a_max, n_samples=2000).compute(path, derivatives=True)
    grid = np.append(np.arange(0.0, t[-1], RVT_DT), t[-1])
    stop_t, _, _, stop_qdd = ToppraTimeParameterizer(v_max, a_max, n_samples=2000,
                                                     mode="stop_at_waypoints").compute(path, derivatives=True)

    def r(values, digits=4):
        return [round(float(v), digits) for v in values]

    return {
        "schema_version": SCHEMA_VERSION,
        "source": "demos/09_toppra_vs_ruckig.py: its PATH, v_max 1 rad/s, a_max 2 rad/s^2 (--j-max default 5)",
        "path": [r(p) for p in path],
        "v_max": 1.0,
        "a_max": 2.0,
        "joint": RVT_JOINT,
        "topp_one_curve": {"duration": round(float(t[-1]), 4), "peak_acc": round(float(np.abs(qdd).max()), 3),
                           "dt": RVT_DT, "qd": r(np.interp(grid, t, qd[:, RVT_JOINT]), 3),
                           "qdd": r(np.interp(grid, t, qdd[:, RVT_JOINT]), 3)},
        "topp_stop_at_q_mid": {"duration": round(float(stop_t[-1]), 4),
                               "peak_acc": round(float(np.abs(stop_qdd).max()), 3)},
        "ruckig": [{"j_max": j, "duration": round(float(RuckigTimeParameterizer(v_max, a_max, np.full(6, j))
                                                        .compute(path, dt=0.001)[0][-1]), 4)} for j in RVT_J_MAX],
    }


FIXTURES: List[Tuple[str, Callable[[], Dict[str, Any]]]] = [
    ("prng.json", build_prng_fixture),
    ("kinematics_2link.json", build_kinematics_2link_fixture),
    ("collision.json", build_collision_fixture),
    ("planners_2link.json", build_planners_2link_fixture),
    ("toppra.json", build_toppra_fixture),
    ("edge_tunnel.json", build_edge_tunnel_fixture),
    ("ur5_ik.json", build_ur5_ik_fixture),
    ("smoothing.json", build_smoothing_fixture),
    ("jacobian_2link.json", build_jacobian_2link_fixture),
    ("tracking_controller.json", build_tracking_controller_fixture),
    ("trajectory_scrubber.json", build_trajectory_scrubber_fixture),
    ("ruckig_vs_toppra.json", build_ruckig_vs_toppra_fixture),
]


def _render_json(payload: Dict[str, Any]) -> str:
    return json.dumps(payload, indent=2) + "\n"


def export_all(out_dir: Path = DEFAULT_OUT_DIR) -> List[Path]:
    """Generate and write every fixture JSON file into ``out_dir``."""
    out_dir.mkdir(parents=True, exist_ok=True)
    written: List[Path] = []
    for filename, builder in FIXTURES:
        path = out_dir / filename
        path.write_text(_render_json(builder()), encoding="utf-8")
        written.append(path)
    return written


# How --check compares a regenerated fixture with the committed one.
#
# The committed JSON is generated on one machine, but CI and the Docker image regenerate it on
# others (linux/amd64, other BLAS/libm builds, numpy 1.x). The same code then differs in the
# last few bits of some floats: measured at most 3.6e-15 across toppra.json, ur5_ik.json and
# smoothing.json, i.e. a few ulps from a different summation order. Byte equality would
# turn that noise into a red build, so floats only have to agree to within
# FLOAT_ABS_TOL + FLOAT_REL_TOL * |value|: about a million times the noise, and still far
# below anything a widget displays or a real change to the algorithms would produce.
# Everything with no rounding in it stays exact: keys, list lengths, types, strings,
# bools, integers (counts, indices, seeds) and every float in the PRNG fixture, whose
# draws the TypeScript port must reproduce bit for bit.
# Integers stay exact even in the seeded planner traces (collision-check counts, path lengths),
# because the fixture code avoids platform-dependent arithmetic where it steers control flow:
# see Planar2LinkRobot.distance.
FLOAT_ABS_TOL = 1e-9
FLOAT_REL_TOL = 1e-9
EXACT_FIXTURES = {"prng.json"}


def first_difference(expected: Any, actual: Any, exact: bool = False, where: str = "$") -> Optional[str]:
    """Describe the first place two parsed JSON values differ, or return None if they agree.

    ``expected`` is what the code generates now, ``actual`` what is committed. Structure,
    strings, bools and ints must match exactly; floats within the tolerance above (or exactly,
    if ``exact``).
    """
    if isinstance(expected, bool) or isinstance(actual, bool) or isinstance(expected, str):
        same = type(expected) is type(actual) and expected == actual
        return None if same else f"{where}: committed {actual!r}, regenerated {expected!r}"
    if isinstance(expected, dict):
        if not isinstance(actual, dict) or set(expected) != set(actual):
            found = sorted(actual) if isinstance(actual, dict) else actual
            return f"{where}: committed keys {found!r}, regenerated keys {sorted(expected)}"
        for key in expected:
            found = first_difference(expected[key], actual[key], exact, f"{where}.{key}")
            if found:
                return found
        return None
    if isinstance(expected, list):
        if not isinstance(actual, list) or len(actual) != len(expected):
            size = len(actual) if isinstance(actual, list) else type(actual).__name__
            return f"{where}: committed length {size}, regenerated length {len(expected)}"
        for i, (e, a) in enumerate(zip(expected, actual)):
            found = first_difference(e, a, exact, f"{where}[{i}]")
            if found:
                return found
        return None
    if type(expected) is not type(actual):
        return (f"{where}: committed {type(actual).__name__} {actual!r}, "
                f"regenerated {type(expected).__name__} {expected!r}")
    if isinstance(expected, float) and not exact:
        if math.isclose(actual, expected, rel_tol=FLOAT_REL_TOL, abs_tol=FLOAT_ABS_TOL):
            return None
        return f"{where}: committed {actual!r}, regenerated {expected!r} (|diff| {abs(actual - expected):.3g})"
    return None if actual == expected else f"{where}: committed {actual!r}, regenerated {expected!r}"


def check_all(out_dir: Path = DEFAULT_OUT_DIR) -> List[str]:
    """Return a list of drift descriptions for any missing or stale fixture file."""
    problems: List[str] = []
    for filename, builder in FIXTURES:
        path = out_dir / filename
        if not path.exists():
            problems.append(f"missing: {path}")
            continue
        committed = json.loads(path.read_text(encoding="utf-8"))
        regenerated = json.loads(_render_json(builder()))   # same float round trip as on disk
        difference = first_difference(regenerated, committed, exact=filename in EXACT_FIXTURES)
        if difference:
            problems.append(f"stale: {path} (committed vs regenerated: {difference})")
    return problems


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify committed fixtures match regenerated output without writing.",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_OUT_DIR,
        help=f"Target directory (default: {DEFAULT_OUT_DIR})",
    )
    args = parser.parse_args(list(argv) if argv is not None else None)

    if args.check:
        problems = check_all(args.out_dir)
        if problems:
            for item in problems:
                print(f"DRIFT: {item}", file=sys.stderr)
            return 1
        print(f"OK: {len(FIXTURES)} fixtures up to date in {args.out_dir}")
        return 0

    written = export_all(args.out_dir)
    for path in written:
        print(f"Wrote {path} ({path.stat().st_size} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
