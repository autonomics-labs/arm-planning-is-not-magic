"""Meshcat-based 3D robot arm visualization.

Renders the UR5 in a browser tab via meshcat. No display server required.
Open the printed URL in any browser.

Requirements:
    meshcat>=0.3.2

The URDF's visuals (meshes, primitives, colours) are read by core.kinematics.urdf_visuals, the same parser
that gives the kinematics its joint frames.
"""

import atexit
import os
import signal
import subprocess
import sys
import threading
import time
import warnings
import weakref
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from core.kinematics.urdf_kinematics import urdf_visuals

try:
    import meshcat
    import meshcat.geometry as g
    import meshcat.transformations as tf
    MESHCAT_AVAILABLE = True
except ImportError:
    MESHCAT_AVAILABLE = False


def _deprecated(old: str, new: str) -> None:
    """Warn that a MeshcatVisualizer method is deprecated since 1.1.0 and goes in 2.0.0."""
    warnings.warn(f"MeshcatVisualizer.{old} is deprecated and will be removed in 2.0.0; use {new}.",
                  DeprecationWarning, stacklevel=3)


# Max joint-space distance [rad] between forward-kinematics samples of a drawn tool path.
TOOL_PATH_STEP = 0.02


def _rgba_to_hex(rgba: List[float]) -> int:
    """Convert [r, g, b, a] floats (0-1) to packed RGB integer for meshcat."""
    r = int(min(1.0, max(0.0, rgba[0])) * 255)
    g_v = int(min(1.0, max(0.0, rgba[1])) * 255)
    b = int(min(1.0, max(0.0, rgba[2])) * 255)
    return (r << 16) | (g_v << 8) | b


def _cylinder_align() -> np.ndarray:
    """Return 4x4 rotation that maps meshcat's Y-aligned cylinder to Z-aligned (URDF convention)."""
    return tf.rotation_matrix(np.pi / 2, [1, 0, 0])


def get_default_ur5_urdf() -> Optional[str]:
    """Return path to the bundled UR5 URDF, or None if not found."""
    from core.kinematics.urdf_kinematics import DEFAULT_URDF_PATH

    return str(DEFAULT_URDF_PATH) if DEFAULT_URDF_PATH.exists() else None


_DEFAULT_LINK_COLORS = [
    [0.2, 0.2, 0.2, 1.0],
    [0.7, 0.7, 0.7, 1.0],
    [0.0, 0.4, 0.6, 1.0],
    [0.7, 0.7, 0.7, 1.0],
    [0.2, 0.2, 0.2, 1.0],
    [0.7, 0.7, 0.7, 1.0],
    [0.2, 0.2, 0.2, 1.0],
    [0.1, 0.1, 0.1, 1.0],
]


_LIVE_VISUALIZERS: "weakref.WeakSet[MeshcatVisualizer]" = weakref.WeakSet()
_SIGTERM_INSTALLED = False


def _cleanup_live_visualizers() -> None:
    """Close every still-open MeshcatVisualizer on interpreter shutdown or signal."""
    for viz in list(_LIVE_VISUALIZERS):
        try:
            viz.close()
        except Exception:
            pass


atexit.register(_cleanup_live_visualizers)


def _install_sigterm_handler() -> None:
    """Ensure SIGTERM reaps owned meshcat server children instead of orphaning them."""
    global _SIGTERM_INSTALLED
    if _SIGTERM_INSTALLED or threading.current_thread() is not threading.main_thread():
        return
    if signal.getsignal(signal.SIGTERM) is not signal.SIG_DFL:
        return
    _SIGTERM_INSTALLED = True

    def _on_sigterm(signum, _frame):
        _cleanup_live_visualizers()
        signal.signal(signal.SIGTERM, signal.SIG_DFL)
        os.kill(os.getpid(), signal.SIGTERM)

    signal.signal(signal.SIGTERM, _on_sigterm)


# The watchdog process: while its parent (our Python process) lives, do nothing; once the parent
# is gone, stop the meshcat server. It also exits as soon as the server exits.
_WATCHDOG_SCRIPT = """
import os, signal, sys, time
parent, server = int(sys.argv[1]), int(sys.argv[2])
def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
while os.getppid() == parent and alive(server):
    time.sleep(0.2)
if alive(server):
    os.kill(server, signal.SIGTERM)
    for _ in range(25):
        if not alive(server):
            break
        time.sleep(0.1)
    else:
        os.kill(server, signal.SIGKILL)
"""


def _start_server_watchdog(server_proc) -> Optional[subprocess.Popen]:
    """Stop meshcat's zmqserver when this process dies, however it dies.

    meshcat starts zmqserver in its own session (start_new_session=True) and only stops it
    from atexit, as does close() here: both need a clean Python exit. A SIGKILL, a timeout, a
    closed terminal (SIGHUP) or a crash would leave the server running under launchd/init. The
    watchdog notices its parent is gone (getppid() changes, on macOS and Linux alike) and
    terminates the server. It runs in its own session too, so a Ctrl+C in the terminal can't
    stop it before it has done its job.
    """
    if not isinstance(server_proc, subprocess.Popen):
        return None  # connected to someone else's server (zmq_url=...), or a test double
    return subprocess.Popen(
        [sys.executable, "-I", "-S", "-c", _WATCHDOG_SCRIPT, str(os.getpid()), str(server_proc.pid)],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )


class MeshcatVisualizer:
    """
    Browser-based 3D visualizer for robot arm trajectories using meshcat.

    Opens a local web server; navigate to the printed URL in any browser.
    """

    def __init__(
        self,
        urdf_path: Optional[str] = None,
        open_browser: bool = True,
        zmq_url: Optional[str] = None,
        base_position: Tuple[float, float, float] = (0, 0, 0),
        fk: Optional[object] = None,
    ):
        if not MESHCAT_AVAILABLE:
            raise ImportError("meshcat is not installed. Install with: pip install meshcat")

        self._closed = False
        self._viz = None
        self._watchdog: Optional[subprocess.Popen] = None
        self.base_position = np.array(base_position)
        self._path_object_paths: List[str] = []
        self._obstacle_count: Dict[str, int] = {"box": 0, "sphere": 0, "cylinder": 0, "marker": 0, "text": 0}
        self._last_ee_pos = np.zeros(3)
        self._last_ee_rot = np.eye(3)

        # Note: upstream meshcat spawns zmqserver with start_new_session=True (and Tornado
        # listening on all interfaces without a host option), so we track live instances
        # and reap window.server_proc on close(), context exit, atexit, and SIGTERM.
        self._viz = meshcat.Visualizer(zmq_url) if zmq_url else meshcat.Visualizer()
        _LIVE_VISUALIZERS.add(self)
        # Reaps the server even when this process dies without running close() (e.g. SIGKILL).
        self._watchdog = _start_server_watchdog(getattr(self._viz.window, "server_proc", None))
        _install_sigterm_handler()
        if open_browser:
            self._viz.open()
        print(f"Meshcat running at: {self._viz.url()}")

        if urdf_path is None:
            urdf_path = get_default_ur5_urdf()
        if urdf_path is None:
            raise FileNotFoundError("No URDF found. Pass urdf_path= or ensure robots/ur5/ur5.urdf exists.")
        # Each link's visuals, in URDF order; meshcat reads the mesh files itself (see _urdf_geom_to_meshcat).
        self._link_visuals: Dict[str, list] = {}
        for visual in urdf_visuals(urdf_path):
            self._link_visuals.setdefault(visual.link, []).append(visual)
        self._urdf_dir = Path(urdf_path).parent
        self._load_robot_geometry()

        self._viz["ground/plane"].set_object(
            g.Box([2.0, 2.0, 0.005]),
            g.MeshLambertMaterial(color=0x888888),
        )
        self._viz["ground/plane"].set_transform(tf.translation_matrix([0, 0, -0.0025]))

        from core.kinematics.urdf_kinematics import URDFKinematics

        if fk is not None:
            self._fk = fk
        elif Path(urdf_path).exists():
            self._fk = URDFKinematics(urdf_path)
        else:
            # Test mocks may pass a placeholder path such as "fake.urdf".
            self._fk = URDFKinematics()

        self.set_joint_positions(np.zeros(6))

    def _load_robot_geometry(self):
        """Parse URDF links and add geometry to meshcat scene."""
        for link_idx, (link, visuals) in enumerate(self._link_visuals.items()):
            fallback_rgba = _DEFAULT_LINK_COLORS[link_idx % len(_DEFAULT_LINK_COLORS)]
            for vis_idx, visual in enumerate(visuals):
                geom = self._urdf_geom_to_meshcat(visual)
                if geom is None:
                    continue
                mat = self._urdf_mat_to_meshcat(visual.rgba, fallback_rgba)
                self._viz[f"robot/{link}/visual_{vis_idx}"].set_object(geom, mat)

    def _urdf_geom_to_meshcat(self, visual) -> Optional[object]:
        """Convert a URDF visual (core.kinematics.urdf_kinematics.Visual) to meshcat geometry: a primitive, or a DAE/STL mesh.

        Mesh paths are relative to the URDF, like the UR5's meshes/visual/*.dae (Universal Robots' own
        meshes, robots/ur5/meshes/NOTICE). Meshcat merges a mesh file into one shape and paints it with
        the link's colour (_DEFAULT_LINK_COLORS); keeping the DAE's own materials breaks the merged mesh
        apart in meshcat's viewer. Returns None for a missing file or an unsupported format.
        """
        if visual.shape == "mesh":
            path = self._urdf_dir / visual.filename
            loaders = {".dae": g.DaeMeshGeometry, ".stl": g.StlMeshGeometry}
            loader = loaders.get(path.suffix.lower())
            return loader.from_file(str(path)) if loader and path.exists() else None
        if visual.shape == "cylinder":
            return g.Cylinder(visual.length, visual.radius)
        if visual.shape == "box":
            return g.Box([float(v) for v in visual.size])
        if visual.shape == "sphere":
            return g.Sphere(visual.radius)
        return None

    def _urdf_mat_to_meshcat(self, rgba, fallback_rgba: List[float]) -> object:
        """A MeshLambertMaterial in the visual's URDF colour, else the link's default colour."""
        if rgba is None:
            rgba = fallback_rgba
        hex_color = _rgba_to_hex(rgba)
        alpha = float(rgba[3])
        return g.MeshLambertMaterial(color=hex_color, opacity=alpha, transparent=(alpha < 1.0))

    def set_joint_positions(self, q: np.ndarray):
        """Set robot joint positions and update all link transforms in meshcat."""
        if len(q) != 6:
            raise ValueError(f"Expected 6 joints, got {len(q)}")

        link_transforms = self._fk.link_transforms(q)

        T_ee = link_transforms.get('ee_link', np.eye(4))
        self._last_ee_pos = T_ee[:3, 3].copy()
        self._last_ee_rot = T_ee[:3, :3].copy()

        for link, visuals in self._link_visuals.items():
            T_world = link_transforms.get(link)
            if T_world is None:
                continue
            for vis_idx, visual in enumerate(visuals):
                origin = visual.origin @ _cylinder_align() if visual.shape == "cylinder" else visual.origin
                T_final = T_world @ origin
                T_final[:3, 3] += self.base_position
                self._viz[f"robot/{link}/visual_{vis_idx}"].set_transform(T_final)

    def visualize_configuration(self, q: np.ndarray, duration: float = 0.0):
        """Visualize a single robot configuration."""
        self.set_joint_positions(q)
        if duration > 0:
            time.sleep(duration)

    def get_end_effector_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Deprecated (removed in 2.0.0): use the model's forward kinematics, e.g. ``robot.fk(q)``."""
        _deprecated("get_end_effector_pose()", "the robot model's forward kinematics, e.g. robot.fk(q)")
        return self._last_ee_pos.copy(), self._last_ee_rot.copy()

    def visualize_trajectory(
        self,
        trajectory: np.ndarray,
        time_stamps: Optional[np.ndarray] = None,
        real_time: bool = True,
        speed: float = 1.0,
        show_ee_trail: bool = True,
        trail_length: int = 100,
    ):
        """Visualize a complete trajectory."""
        n = len(trajectory)
        if trajectory.ndim != 2 or trajectory.shape[1] != 6:
            raise ValueError(f"trajectory must be shape (N, 6), got {trajectory.shape}")
        if time_stamps is None:
            time_stamps = np.linspace(0, 1, n)

        ee_trail: List[np.ndarray] = []
        last_frame = time.time()

        for i, q in enumerate(trajectory):
            self.set_joint_positions(q)

            if show_ee_trail:
                ee_trail.append(self._last_ee_pos.copy())
                while len(ee_trail) > trail_length:
                    ee_trail.pop(0)
                if len(ee_trail) >= 2:
                    pts = np.array(ee_trail).T
                    self._viz["trail/line"].set_object(
                        g.Line(
                            g.PointsGeometry(pts.astype(np.float32)),
                            g.LineBasicMaterial(color=0x00FF00, linewidth=2),
                        )
                    )

            if real_time and i < n - 1:
                dt = (time_stamps[i + 1] - time_stamps[i]) / speed
                elapsed = time.time() - last_frame
                sleep_time = dt - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)
                last_frame = time.time()

    def tool_path(
        self,
        configs: np.ndarray,
        fk_func: Optional[Callable] = None,
        max_step: float = TOOL_PATH_STEP,
    ) -> np.ndarray:
        """End-effector positions along the motion through `configs`, shape (M, 3).

        Between two configurations the arm moves in a straight line in JOINT space, which is
        a curve in Cartesian space. Joining the waypoints' end-effector positions with straight
        lines would draw a path the tool never takes, one that can cut straight through an
        obstacle the arm actually goes around. So every joint-space segment is sampled at most
        `max_step` radians apart and each sample goes through forward kinematics.
        """
        configs = np.asarray(configs, dtype=float)
        dense = [configs[0]]
        for a, b in zip(configs[:-1], configs[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(b - a) / max_step)))
            dense.extend(a + (b - a) * (k / n) for k in range(1, n + 1))
        return np.array(self._compute_ee_positions(np.array(dense), fk_func))

    def _compute_ee_positions(
        self,
        path: np.ndarray,
        fk_func: Optional[Callable],
    ) -> List[np.ndarray]:
        """Compute EE world positions for each configuration in path (no interpolation)."""
        positions = []
        for q in path:
            if fk_func is not None:
                result = fk_func(q)
                if isinstance(result, tuple):
                    pos = np.array(result[0])
                else:
                    pos = np.array(result[:3, 3])
                if pos.shape != (3,):
                    raise ValueError(
                        f"fk_func must return a (3,) position vector (or tuple with one). "
                        f"Got shape {pos.shape}. If returning a 4x4 matrix, pass it directly "
                        f"(not wrapped in a tuple)."
                    )
            else:
                pos = self._fk.link_transforms(q)["ee_link"][:3, 3].copy()
            positions.append(pos)
        return positions

    def visualize_path(
        self,
        path: np.ndarray,
        fk_func: Optional[Callable] = None,
        color: Tuple[float, float, float] = (1.0, 0.5, 0.0),
        line_width: float = 3,
        show_waypoints: bool = True,
        waypoint_color: Tuple[float, float, float] = (1.0, 0.0, 0.0),
        waypoint_size: float = 0.015,
        lifetime: float = 0,  # not supported by meshcat; reserved for API compatibility
    ) -> List[str]:
        """Draw the path the tool really takes (see tool_path), with markers at the waypoints."""
        self.clear_path()
        if len(path) < 2:
            return []

        ee_positions = self._compute_ee_positions(path, fk_func)   # markers: the real waypoints

        hex_line = _rgba_to_hex([*color, 1.0])
        pts = self.tool_path(path, fk_func).T.astype(np.float32)   # line: the real tool path
        line_mat = g.LineBasicMaterial(color=hex_line, linewidth=int(line_width))
        self._viz["path/line"].set_object(g.Line(g.PointsGeometry(pts), line_mat))
        created = ["path/line"]

        if show_waypoints:
            hex_wp = _rgba_to_hex([*waypoint_color, 1.0])
            wp_mat = g.MeshLambertMaterial(color=hex_wp)
            for i, pos in enumerate(ee_positions):
                wp_path = f"path/waypoints/{i}"
                self._viz[wp_path].set_object(g.Sphere(waypoint_size), wp_mat)
                self._viz[wp_path].set_transform(tf.translation_matrix(pos))
                created.append(wp_path)

        self._path_object_paths = created
        return created

    def visualize_trajectory_path(
        self,
        trajectory: np.ndarray,
        fk_func: Optional[Callable] = None,
        color: Tuple[float, float, float] = (0.0, 0.7, 1.0),
        line_width: float = 2,
        sample_every: int = 5,
        lifetime: float = 0,  # not supported by meshcat; reserved for API compatibility
    ) -> List[str]:
        """Deprecated (removed in 2.0.0): use ``visualize_path(trajectory, show_waypoints=False)``."""
        _deprecated("visualize_trajectory_path()", "visualize_path(trajectory, show_waypoints=False)")
        sampled = trajectory[::sample_every]
        if not np.array_equal(sampled[-1], trajectory[-1]):
            sampled = np.vstack([sampled, trajectory[-1]])
        return self.visualize_path(
            sampled, fk_func=fk_func, color=color, line_width=line_width, show_waypoints=False,
        )

    def clear_path(self):
        """Delete all path visualization objects from the scene."""
        self._viz["path"].delete()
        self._path_object_paths = []

    def add_box(
        self,
        center: Tuple[float, float, float],
        size: Tuple[float, float, float],
        color: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.7),
    ) -> str:
        """Add a box obstacle. Returns meshcat path string."""
        n = self._obstacle_count["box"]
        self._obstacle_count["box"] += 1
        path = f"obstacles/box_{n}"
        mat = g.MeshLambertMaterial(
            color=_rgba_to_hex(list(color[:3]) + [1.0]),
            opacity=float(color[3]),
            transparent=(color[3] < 1.0),
        )
        self._viz[path].set_object(g.Box([float(s) for s in size]), mat)
        self._viz[path].set_transform(tf.translation_matrix(list(center)))
        return path

    def add_sphere(
        self,
        center: Tuple[float, float, float],
        radius: float,
        color: Tuple[float, float, float, float] = (0.0, 1.0, 0.0, 0.7),
    ) -> str:
        """Add a sphere obstacle. Returns meshcat path string."""
        n = self._obstacle_count["sphere"]
        self._obstacle_count["sphere"] += 1
        path = f"obstacles/sphere_{n}"
        mat = g.MeshLambertMaterial(
            color=_rgba_to_hex(list(color[:3]) + [1.0]),
            opacity=float(color[3]),
            transparent=(color[3] < 1.0),
        )
        self._viz[path].set_object(g.Sphere(radius), mat)
        self._viz[path].set_transform(tf.translation_matrix(list(center)))
        return path

    def add_cylinder(
        self,
        center: Tuple[float, float, float],
        radius: float,
        height: float,
        color: Tuple[float, float, float, float] = (0.0, 0.0, 1.0, 0.7),
    ) -> str:
        """Add a vertical cylinder obstacle. Returns meshcat path string."""
        n = self._obstacle_count["cylinder"]
        self._obstacle_count["cylinder"] += 1
        path = f"obstacles/cylinder_{n}"
        mat = g.MeshLambertMaterial(
            color=_rgba_to_hex(list(color[:3]) + [1.0]),
            opacity=float(color[3]),
            transparent=(color[3] < 1.0),
        )
        self._viz[path].set_object(g.Cylinder(height, radius), mat)
        T = tf.translation_matrix(list(center)) @ _cylinder_align()
        self._viz[path].set_transform(T)
        return path

    def add_marker(
        self,
        position: Tuple[float, float, float],
        color: Tuple[float, float, float] = (1, 0, 0),
        size: float = 0.05,
        lifetime: float = 0,  # not supported by meshcat; reserved for API compatibility
    ) -> str:
        """Add a small sphere marker. Returns meshcat path string."""
        n = self._obstacle_count["marker"]
        self._obstacle_count["marker"] += 1
        path = f"obstacles/marker_{n}"
        mat = g.MeshLambertMaterial(color=_rgba_to_hex(list(color) + [1.0]))
        self._viz[path].set_object(g.Sphere(size), mat)
        self._viz[path].set_transform(tf.translation_matrix(list(position)))
        return path

    def remove_body(self, path: str):
        """Remove an obstacle or marker from the scene."""
        self._viz[path].delete()

    def add_text(
        self,
        text: str,
        position: Tuple[float, float, float],
        color: Tuple[float, float, float] = (1, 1, 1),
        size: float = 1.5,
        lifetime: float = 0,  # not supported by meshcat; reserved for API compatibility
    ) -> str:
        """Deprecated (removed in 2.0.0): meshcat has no text, so this only draws a dot and prints the label."""
        _deprecated("add_text()", "add_marker() for the dot, and print() for the label")
        return self._add_label(text, position, color, size)

    def _add_label(self, text, position, color=(1, 1, 1), size=1.5) -> str:
        """A small dot at `position`, with the label printed to stdout (meshcat has no native text)."""
        n = self._obstacle_count["text"]
        self._obstacle_count["text"] += 1
        path = f"labels/text_{n}"
        hex_color = _rgba_to_hex(list(color) + [1.0])
        sphere_radius = max(0.005, size * 0.008)
        self._viz[path].set_object(g.Sphere(sphere_radius), g.MeshLambertMaterial(color=hex_color))
        self._viz[path].set_transform(tf.translation_matrix(list(position)))
        print(f"[label] {text} @ {tuple(round(float(v), 3) for v in position)}")
        return path

    _PLANNER_COLORS = [
        (0.12, 0.47, 0.71),
        (1.00, 0.50, 0.05),
        (0.17, 0.63, 0.17),
        (0.84, 0.15, 0.16),
        (0.58, 0.40, 0.74),
        (0.55, 0.34, 0.29),
        (0.89, 0.47, 0.76),
    ]

    def visualize_multi_planner_trajectories(
        self,
        planner_results: Dict,
        fk_func: Optional[Callable] = None,
        show_labels: bool = True,
        line_width: float = 3,
        sample_every: int = 3,
    ) -> Dict:
        """Draw all planner trajectories simultaneously with different colors."""
        all_paths: Dict[str, List[str]] = {}

        for idx, (name, result) in enumerate(planner_results.items()):
            traj = result.get("trajectory")
            if traj is None:
                continue

            color = self._PLANNER_COLORS[idx % len(self._PLANNER_COLORS)]
            sampled = traj[::sample_every]
            if not np.array_equal(sampled[-1], traj[-1]):
                sampled = np.vstack([sampled, traj[-1]])

            ee_positions = list(self.tool_path(sampled, fk_func))
            hex_color = _rgba_to_hex(list(color) + [1.0])
            pts = np.array(ee_positions).T.astype(np.float32)
            line_path = f"path/{name}/line"
            self._viz[line_path].set_object(
                g.Line(
                    g.PointsGeometry(pts),
                    g.LineBasicMaterial(color=hex_color, linewidth=int(line_width)),
                )
            )
            created = [line_path]
            self._path_object_paths.append(line_path)

            if show_labels and ee_positions:
                mid = len(ee_positions) // 2
                label_pos = list(ee_positions[mid])
                label_pos[2] += 0.05 * (idx + 1)
                label_path = self._add_label(name, tuple(label_pos), color=color)
                created.append(label_path)

            all_paths[name] = created

        return all_paths

    @property
    def url(self) -> str:
        """URL of the meshcat web interface."""
        return self._viz.url()

    def close(self):
        """Stop the owned meshcat zmqserver subprocess and close the ZMQ socket."""
        if getattr(self, "_closed", True):
            return
        self._closed = True
        window = getattr(getattr(self, "_viz", None), "window", None)
        if window is None:
            return
        zmq_socket = getattr(window, "zmq_socket", None)
        if zmq_socket is not None:
            try:
                zmq_socket.close(linger=0)
            except Exception:
                pass
        proc = getattr(window, "server_proc", None)
        if isinstance(proc, subprocess.Popen) and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1)
        watchdog = getattr(self, "_watchdog", None)
        if watchdog is not None and watchdog.poll() is None:
            watchdog.kill()  # its job is done: the server is already stopped
            watchdog.wait(timeout=1)

    def __del__(self):
        self.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
