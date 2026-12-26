"""The 3D viewer: the arm, the scene and the tool's path in a browser tab, served by viser.

Requirements:
    pip install -e ".[viser]"    (viser with its URDF loader)

The server runs inside this Python process (viser's threads), on http://127.0.0.1:8080 by default: this machine
only. Pass host="0.0.0.0" (or set VISER_HOST) only on a network you trust, as the Docker setup does inside its
container. If the port is busy, viser takes the next free one, and `url` says which.

The arm is drawn by viser's URDF loader from the robot's own URDF and meshes. It is posed from our joint angles,
matched to the loader's joints by name (a loader may order them differently). The tool centre point (TCP) carries an
RGB frame (x red, y green, z blue) computed by our forward kinematics, and `set_goal()` adds a goal frame with a
TCP-vs-goal readout in the panel: position error in mm, orientation error in degrees.

This is the only file in the course that imports viser.
"""

import importlib.util
import os
import sys
import time
import webbrowser
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

try:
    import viser
    from viser.extras import ViserUrdf
    from viser.transforms import SO3
    VISER_AVAILABLE = True
except ImportError:
    VISER_AVAILABLE = False


# Max joint-space distance [rad] between forward-kinematics samples of a drawn tool path.
TOOL_PATH_STEP = 0.02
# "At the goal" for the TCP-vs-goal readout.
POS_TOL_MM, ROT_TOL_DEG = 1.0, 0.5

_PLANNER_COLORS = [
    (0.12, 0.47, 0.71),
    (1.00, 0.50, 0.05),
    (0.17, 0.63, 0.17),
    (0.84, 0.15, 0.16),
    (0.58, 0.40, 0.74),
    (0.55, 0.34, 0.29),
    (0.89, 0.47, 0.76),
]


def pose_error(T: np.ndarray, T_goal: np.ndarray) -> Tuple[float, float]:
    """Position error [mm] and orientation error [deg] between two 4x4 poses.

    The orientation error is the angle of the rotation that takes one frame to the other, R^T R_goal.
    """
    pos_mm = 1000.0 * float(np.linalg.norm(T[:3, 3] - T_goal[:3, 3]))
    cos = (np.trace(T[:3, :3].T @ T_goal[:3, :3]) - 1.0) / 2.0
    return pos_mm, float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0))))


def _rgb255(color) -> Tuple[int, int, int]:
    return tuple(int(round(255 * min(1.0, max(0.0, float(c))))) for c in color[:3])


def _pose(T: np.ndarray) -> dict:
    """position and wxyz keywords for a viser node at pose T."""
    return {"position": tuple(float(v) for v in T[:3, 3]), "wxyz": tuple(SO3.from_matrix(T[:3, :3]).wxyz)}


def _segments(points: np.ndarray) -> np.ndarray:
    """(N, 3) points -> (N-1, 2, 3) line segments joining them."""
    points = np.asarray(points, dtype=np.float32)
    return np.stack([points[:-1], points[1:]], axis=1)


def live_view_problem() -> Optional[str]:
    """Why a notebook can't show the live viewer here, in one line; None when it can.

    The viewer is a web server in the kernel's process, so it needs a kernel that can open a socket
    (JupyterLite's in-browser Python can't) and a page that can reach it (Colab's proxy is not known to carry
    viser's websocket; see .agent-coord/viser-notebooks/REPORT.md).
    """
    if sys.platform == "emscripten":
        return "Live 3D view: not supported in JupyterLite (the viewer is a web server, and a browser tab can't run one)."
    if "google.colab" in sys.modules:
        return "Live 3D view: not supported in Google Colab (its proxy has not been shown to carry the viewer's websocket)."
    if not VISER_AVAILABLE:
        return 'Live 3D view: viser is not installed. Run  pip install -e ".[notebooks,viser]"  and restart the kernel.'
    return None


def get_default_ur5_urdf() -> Optional[str]:
    """Return path to the bundled UR5 URDF, or None if not found."""
    from core.kinematics.urdf_kinematics import DEFAULT_URDF_PATH

    return str(DEFAULT_URDF_PATH) if DEFAULT_URDF_PATH.exists() else None


class ViserVisualizer:
    """Browser-based 3D visualizer for robot arm motions, using viser. Open the printed URL in any browser."""

    def __init__(
        self,
        urdf_path: Optional[str] = None,
        open_browser: bool = True,
        host: Optional[str] = None,
        port: int = 8080,
        base_position: Tuple[float, float, float] = (0, 0, 0),
        fk: Optional[object] = None,
    ):
        if not VISER_AVAILABLE:
            raise ImportError('viser is not installed. Install with: pip install -e ".[viser]"')
        from core.kinematics.urdf_kinematics import URDFKinematics

        if urdf_path is None:
            urdf_path = get_default_ur5_urdf()
        if urdf_path is None:
            raise FileNotFoundError("No URDF found. Pass urdf_path= or ensure robots/ur5/ur5.urdf exists.")
        self._fk = fk if fk is not None else URDFKinematics(urdf_path)
        self.base_position = np.array(base_position, dtype=float)
        self._closed = False
        self._handles: Dict[str, object] = {}
        self._path_names: List[str] = []
        self._count: Dict[str, int] = {}
        self._goal: Optional[np.ndarray] = None
        self._readout = self._badge = None

        self._host = host or os.environ.get("VISER_HOST", "127.0.0.1")
        self._server = viser.ViserServer(host=self._host, port=port, verbose=False)
        self._server.scene.set_up_direction("+z")
        self._server.gui.configure_theme(show_logo=False, show_share_button=False)   # sharing would use viser's relay
        self._server.initial_camera.position = tuple(self.base_position + (0.95, -0.75, 0.8))
        self._server.initial_camera.look_at = tuple(self.base_position + (0.12, 0.18, 0.32))
        self._server.scene.add_grid("/ground", width=2.4, height=2.4, cell_size=0.1, section_size=0.5,
                                    cell_color=(215, 222, 231), section_color=(177, 188, 202),
                                    position=tuple(self.base_position))

        self._server.scene.add_frame("/robot", show_axes=False, position=tuple(self.base_position))
        self._urdf = ViserUrdf(self._server, Path(urdf_path), root_node_name="/robot")
        ours = [joint.name for joint in self._fk.joints]
        # Our joint i drives the loader's joint _order[i]: matched by name, never by position.
        self._loader_joints = self._urdf.get_actuated_joint_names()
        self._order = [self._loader_joints.index(name) for name in ours]
        self._tcp = self._server.scene.add_frame("/tcp", axes_length=0.105, axes_radius=0.004, origin_radius=0.009,
                                                 origin_color=(255, 100, 0))
        self._last_q = np.zeros(len(ours))

        print(f"Viser running at: {self.url}")
        if open_browser:
            webbrowser.open(self.url)
        self.set_joint_positions(self._last_q)

    # The robot

    def set_joint_positions(self, q: np.ndarray):
        """Pose the arm (and its TCP frame, and the goal readout) at joint angles q."""
        q = np.asarray(q, dtype=float)
        if q.shape != self._last_q.shape:
            raise ValueError(f"Expected {len(self._last_q)} joints, got {len(q)}")
        cfg = np.zeros(len(self._loader_joints))
        cfg[self._order] = q
        T = self._tool_pose(q)
        with self._server.atomic():                       # the arm and its TCP frame move together
            self._urdf.update_cfg(cfg)
            self._tcp.position, self._tcp.wxyz = _pose(T)["position"], _pose(T)["wxyz"]
        self._last_q = q.copy()
        if self._goal is not None:
            self._show_error(T)

    def _tool_pose(self, q) -> np.ndarray:
        T = np.array(self._fk.forward_kinematics(q), dtype=float)
        T[:3, 3] += self.base_position
        return T

    def visualize_configuration(self, q: np.ndarray, duration: float = 0.0):
        """Visualize a single robot configuration."""
        self.set_joint_positions(q)
        if duration > 0:
            time.sleep(duration)

    def visualize_trajectory(
        self,
        trajectory: np.ndarray,
        time_stamps: Optional[np.ndarray] = None,
        real_time: bool = True,
        speed: float = 1.0,
        show_ee_trail: bool = True,
        trail_length: int = 100,
    ):
        """Play a trajectory (N joint configurations), in real time by default, with a trail behind the tool."""
        trajectory = np.asarray(trajectory, dtype=float)
        if trajectory.ndim != 2 or trajectory.shape[1] != len(self._last_q):
            raise ValueError(f"trajectory must be shape (N, {len(self._last_q)}), got {trajectory.shape}")
        n = len(trajectory)
        if time_stamps is None:
            time_stamps = np.linspace(0, 1, n)
        trail: List[np.ndarray] = []
        last_frame = time.time()
        for i, q in enumerate(trajectory):
            self.set_joint_positions(q)
            if show_ee_trail:
                trail = (trail + [self._tool_pose(q)[:3, 3]])[-trail_length:]
                if len(trail) >= 2:
                    self._put("/trail", self._server.scene.add_line_segments(
                        "/trail", points=_segments(np.array(trail)), colors=(0, 200, 0), thickness=3.0,
                        thickness_units="screen"))
            if real_time and i < n - 1:
                sleep = (time_stamps[i + 1] - time_stamps[i]) / speed - (time.time() - last_frame)
                if sleep > 0:
                    time.sleep(sleep)
                last_frame = time.time()

    # The goal, and how far the TCP is from it

    def set_goal(self, T_goal: np.ndarray, pos_tol_mm: float = POS_TOL_MM, rot_tol_deg: float = ROT_TOL_DEG) -> str:
        """Show a 6-D goal pose as a large RGB frame with a ring, and the TCP-vs-goal error in the panel."""
        self._goal = np.array(T_goal, dtype=float)
        self._tol = (pos_tol_mm, rot_tol_deg)
        self._put("/goal", self._server.scene.add_frame(
            "/goal", axes_length=0.16, axes_radius=0.007, origin_radius=0.014, origin_color=(240, 210, 0),
            **_pose(self._goal)))
        ring = [[0.085 * np.cos(a), 0.085 * np.sin(a), 0.0] for a in np.linspace(0, 2 * np.pi, 64, endpoint=False)]
        self._put("/goal/ring", self._server.scene.add_spline_catmull_rom(
            "/goal/ring", points=np.array(ring), closed=True, thickness=4.0, thickness_units="screen",
            color=(240, 190, 0)))
        if self._readout is None:
            self._readout = self._server.gui.add_markdown("")
            self._badge = self._server.gui.add_button("TCP at goal: no", color="gray")   # a status badge
        self._show_error(self._tool_pose(self._last_q))
        return "/goal"

    def _show_error(self, T: np.ndarray):
        pos_mm, rot_deg = pose_error(T, self._goal)
        pos_tol, rot_tol = self._tol
        self._readout.content = (f"**TCP vs goal**  \nposition error: {pos_mm:.1f} mm  \n"
                                 f"orientation error: {rot_deg:.2f}°")
        ok = pos_mm <= pos_tol and rot_deg <= rot_tol
        self._badge.label = f"TCP at goal: {'yes' if ok else 'no'} (within {pos_tol:g} mm and {rot_tol:g}°)"
        self._badge.color = "green" if ok else "gray"

    # Paths

    def tool_path(self, configs: np.ndarray, fk_func: Optional[Callable] = None,
                  max_step: float = TOOL_PATH_STEP) -> np.ndarray:
        """End-effector positions along the motion through `configs`, shape (M, 3).

        Between two configurations the arm moves in a straight line in JOINT space, which is a curve in Cartesian
        space. Joining the waypoints' end-effector positions with straight lines would draw a path the tool never
        takes, one that can cut straight through an obstacle the arm actually goes around. So every joint-space
        segment is sampled at most `max_step` radians apart and each sample goes through forward kinematics.
        """
        configs = np.asarray(configs, dtype=float)
        dense = [configs[0]]
        for a, b in zip(configs[:-1], configs[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(b - a) / max_step)))
            dense.extend(a + (b - a) * (k / n) for k in range(1, n + 1))
        return np.array(self._ee_positions(np.array(dense), fk_func))

    def _ee_positions(self, path: np.ndarray, fk_func: Optional[Callable]) -> List[np.ndarray]:
        """The tool's position at each configuration (no interpolation)."""
        positions = []
        for q in path:
            if fk_func is None:
                positions.append(self._tool_pose(q)[:3, 3])
                continue
            result = fk_func(q)
            pos = np.array(result[0]) if isinstance(result, tuple) else np.array(result[:3, 3])
            if pos.shape != (3,):
                raise ValueError(f"fk_func must return a (3,) position vector (or a tuple with one), or a 4x4 "
                                 f"matrix. Got shape {pos.shape}.")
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
        lifetime: float = 0,  # accepted, and ignored: a drawn path stays until clear_path()
    ) -> List[str]:
        """Draw the path the tool really takes (see tool_path), with markers at the waypoints."""
        self.clear_path()
        if len(path) < 2:
            return []
        created = [self._put("/path/line", self._server.scene.add_line_segments(
            "/path/line", points=_segments(self.tool_path(path, fk_func)), colors=_rgb255(color),
            thickness=float(line_width), thickness_units="screen"))]
        if show_waypoints:
            for i, pos in enumerate(self._ee_positions(path, fk_func)):
                created.append(self._put(f"/path/waypoints/{i}", self._server.scene.add_icosphere(
                    f"/path/waypoints/{i}", radius=waypoint_size, color=_rgb255(waypoint_color),
                    position=tuple(pos))))
        self._path_names = created
        return created

    def clear_path(self):
        """Delete every path drawn by visualize_path and visualize_multi_planner_trajectories."""
        for name in self._path_names:
            self.remove_body(name)
        self._path_names = []

    def visualize_multi_planner_trajectories(
        self,
        planner_results: Dict,
        fk_func: Optional[Callable] = None,
        show_labels: bool = True,
        line_width: float = 3,
        sample_every: int = 3,
    ) -> Dict:
        """Draw every planner's tool path at once, one colour each, with its name as a label."""
        all_paths: Dict[str, List[str]] = {}
        for idx, (name, result) in enumerate(planner_results.items()):
            traj = result.get("trajectory")
            if traj is None:
                continue
            color = _PLANNER_COLORS[idx % len(_PLANNER_COLORS)]
            sampled = traj[::sample_every]
            if not np.array_equal(sampled[-1], traj[-1]):
                sampled = np.vstack([sampled, traj[-1]])
            points = self.tool_path(sampled, fk_func)
            key = f"/path/{idx}"
            created = [self._put(f"{key}/line", self._server.scene.add_line_segments(
                f"{key}/line", points=_segments(points), colors=_rgb255(color), thickness=float(line_width),
                thickness_units="screen"))]
            if show_labels and len(points):
                label_pos = points[len(points) // 2] + (0.0, 0.0, 0.05 * (idx + 1))
                created.append(self._put(f"{key}/label", self._server.scene.add_label(
                    f"{key}/label", text=str(name), position=tuple(label_pos))))
            self._path_names += created
            all_paths[name] = created
        return all_paths

    # Obstacles and markers

    def _next(self, kind: str) -> str:
        n = self._count.get(kind, 0)
        self._count[kind] = n + 1
        return f"/obstacles/{kind}_{n}"

    def add_box(self, center, size, color=(1.0, 0.0, 0.0, 0.7)) -> str:
        """Add a box obstacle. Returns its name."""
        name = self._next("box")
        return self._put(name, self._server.scene.add_box(
            name, dimensions=tuple(float(s) for s in size), position=tuple(center), color=_rgb255(color),
            opacity=float(color[3]) if len(color) > 3 else None))

    def add_sphere(self, center, radius, color=(0.0, 1.0, 0.0, 0.7)) -> str:
        """Add a sphere obstacle. Returns its name."""
        name = self._next("sphere")
        return self._put(name, self._server.scene.add_icosphere(
            name, radius=float(radius), position=tuple(center), color=_rgb255(color),
            opacity=float(color[3]) if len(color) > 3 else None))

    def add_cylinder(self, center, radius, height, color=(0.0, 0.0, 1.0, 0.7)) -> str:
        """Add a vertical (z-axis) cylinder obstacle. Returns its name."""
        name = self._next("cylinder")
        return self._put(name, self._server.scene.add_cylinder(
            name, radius=float(radius), height=float(height), position=tuple(center), color=_rgb255(color),
            opacity=float(color[3]) if len(color) > 3 else None))

    def add_marker(self, position, color=(1, 0, 0), size=0.05, lifetime=0) -> str:
        """Add a small sphere marker. Returns its name. (lifetime is accepted, and ignored.)"""
        name = self._next("marker")
        return self._put(name, self._server.scene.add_icosphere(
            name, radius=float(size), position=tuple(position), color=_rgb255(color)))

    def remove_body(self, path: str):
        """Remove an obstacle, marker or path from the scene."""
        handle = self._handles.pop(path, None)
        if handle is not None:
            handle.remove()

    def _put(self, name: str, handle) -> str:
        """Keep the handle of the node just added under `name` (viser replaces a node added under the same name)."""
        self._handles[name] = handle
        return name

    # In a notebook

    _notebook_viewer: Optional["ViserVisualizer"] = None

    @classmethod
    def for_notebook(cls, **kwargs) -> "ViserVisualizer":
        """A viewer for a notebook cell. The kernel's previous one is closed first, so re-running the cell reuses the
        port (an unclosed server keeps it, and the new viewer would move to the next one). Opens no browser tab."""
        if cls._notebook_viewer is not None:
            cls._notebook_viewer.close()
        kwargs.setdefault("open_browser", False)
        cls._notebook_viewer = cls(**kwargs)
        return cls._notebook_viewer

    def notebook_url(self) -> str:
        """Where this notebook's page reaches the viewer: through jupyter-server-proxy on a JupyterHub or Binder
        (the page's own address plus /proxy/PORT/, so no extra open port), else the viewer's own address."""
        prefix = os.environ.get("JUPYTERHUB_SERVICE_PREFIX")
        if prefix and importlib.util.find_spec("jupyter_server_proxy") is not None:
            return f"{prefix.rstrip('/')}/proxy/{self._server.get_port()}/"
        return self.url

    def notebook_view(self, height: int = 480):
        """The live viewer as an IFrame: ``viz.notebook_view()`` as a cell's last line shows it in the output, and
        later cells that pose the arm move it. Local Jupyter, VS Code and JupyterHub only (see live_view_problem).
        The address is printed too, to open in a browser tab."""
        from IPython.display import IFrame

        url = self.notebook_url()
        print(f"Live viewer: {self.url}  (the same viewer, in a browser tab)")
        return IFrame(url, width="100%", height=height)

    def show_in_notebook(self, height: int = 480) -> None:
        """Display ``notebook_view()`` in the cell's output (for a cell that shows it from inside an ``if``)."""
        from IPython.display import display

        display(self.notebook_view(height))

    # The server

    @property
    def url(self) -> str:
        """The viewer's address. A server listening on every interface is reached at localhost from here."""
        host = "localhost" if self._host in ("0.0.0.0", "::", "127.0.0.1") else self._host
        return f"http://{host}:{self._server.get_port()}"

    def close(self):
        """Stop the viewer's server (its threads end and the port is freed)."""
        if self._closed:
            return
        self._closed = True
        self._server.stop()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
