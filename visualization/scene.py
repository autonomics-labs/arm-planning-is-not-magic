"""Shared 3D obstacle scene and headless visualizer helpers for demos.

Defining obstacles once via ``Scene`` guarantees the exact same shapes checked
by ``ShapeCollisionManager`` are drawn in ``MeshcatVisualizer``.
"""

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple, Union

import numpy as np

from core._deprecation import deprecated
from core.collision_manager import Box, Cylinder, ShapeCollisionManager, Sphere

# Visualizer methods deprecated in 1.1.0 and removed in 2.0.0, with their replacements. MeshcatVisualizer and
# HeadlessVisualizer both warn from this table, so the two always say the same thing.
DEPRECATED_METHODS = {
    "get_end_effector_pose()": "the robot model's forward kinematics, e.g. robot.fk(q)",
    "visualize_trajectory_path()": "visualize_path(trajectory, show_waypoints=False)",
    "add_text()": "add_marker() for the dot, and print() for the label",
}


def warn_deprecated_method(visualizer: str, method: str) -> None:
    """Warn that ``visualizer.method`` goes in 2.0.0 (called first thing in the deprecated method)."""
    deprecated(f"{visualizer}.{method}", DEPRECATED_METHODS[method], stacklevel=4)

ShapeType = Union[Box, Sphere, Cylinder]


@dataclass
class SceneObstacle:
    """One workspace obstacle paired with its display color and optional label."""

    shape: ShapeType
    color: Tuple[float, float, float, float] = (0.85, 0.25, 0.25, 0.75)
    label: str = ""


@dataclass
class Scene:
    """Single source of truth for workspace obstacles used by collision + Meshcat."""

    obstacles: List[SceneObstacle] = field(default_factory=list)
    floor: Optional[Box] = None

    @property
    def collision_shapes(self) -> List[ShapeType]:
        """Workspace obstacle shapes (matching what ``draw()`` renders)."""
        return [obs.shape for obs in self.obstacles]

    @property
    def all_collision_shapes(self) -> List[ShapeType]:
        """All shapes passed to ``ShapeCollisionManager`` (optional floor + obstacles)."""
        shapes: List[ShapeType] = list(self.collision_shapes)
        if self.floor is not None:
            shapes.insert(0, self.floor)
        return shapes

    def scaled(self, factors) -> "Scene":
        """A copy with every obstacle scaled about the robot base by ``(sx, sy, sz)``.

        Centres and box sizes scale per axis; a sphere's radius by the smallest factor, a cylinder's
        radius by the smaller horizontal factor and its height by ``sz``. Used to move a scene built
        around the UR5 to the same place for a smaller or larger arm (``scene_scale``).
        """
        k = np.asarray(factors, dtype=float)

        def scale(shape):
            if isinstance(shape, Box):
                return Box(shape.center * k, shape.size * k)
            if isinstance(shape, Sphere):
                return Sphere(shape.center * k, shape.radius * float(k.min()))
            return Cylinder(shape.center * k, shape.radius * float(min(k[0], k[1])), shape.height * float(k[2]))

        return Scene(obstacles=[SceneObstacle(scale(o.shape), o.color, o.label) for o in self.obstacles],
                     floor=self.floor)

    def apply_collision(self, robot_model) -> ShapeCollisionManager:
        """Build a ``ShapeCollisionManager`` from this scene and attach it to ``robot_model``."""
        cm = ShapeCollisionManager(robot_model, shapes=self.all_collision_shapes)
        robot_model.set_collision_manager(cm)
        return cm

    def draw(self, viz) -> List[str]:
        """Draw every workspace obstacle into ``viz`` using its collision geometry."""
        created: List[str] = []
        for obs in self.obstacles:
            s = obs.shape
            center = tuple(float(v) for v in s.center)
            if isinstance(s, Box):
                size = tuple(float(v) for v in s.size)
                created.append(viz.add_box(center=center, size=size, color=obs.color))
            elif isinstance(s, Sphere):
                created.append(viz.add_sphere(center=center, radius=float(s.radius), color=obs.color))
            elif isinstance(s, Cylinder):
                created.append(
                    viz.add_cylinder(
                        center=center,
                        radius=float(s.radius),
                        height=float(s.height),
                        color=obs.color,
                    )
                )
        return created


class HeadlessVisualizer:
    """No-op MeshcatVisualizer drop-in for ``--headless`` runs (no ZMQ server or sleeps)."""

    def __init__(self):
        self._count = 0
        self._last_ee = (np.zeros(3), np.eye(3))

    @property
    def url(self) -> str:
        return "(headless)"

    def set_joint_positions(self, q: np.ndarray) -> None:
        if len(q) != 6:
            raise ValueError(f"Expected 6 joints, got {len(q)}")

    def visualize_configuration(self, q: np.ndarray, duration: float = 0.0) -> None:
        self.set_joint_positions(q)

    def get_end_effector_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Deprecated (removed in 2.0.0): use the model's forward kinematics, e.g. ``robot.fk(q)``."""
        warn_deprecated_method("HeadlessVisualizer", "get_end_effector_pose()")
        return self._last_ee

    def visualize_trajectory(self, trajectory: np.ndarray, **_kwargs) -> None:
        if len(trajectory) > 0:
            self.set_joint_positions(trajectory[-1])

    def visualize_path(self, path, **_kwargs) -> None:
        pass

    def visualize_trajectory_path(self, trajectory, **_kwargs) -> str:
        """Deprecated (removed in 2.0.0): use ``visualize_path(trajectory, show_waypoints=False)``."""
        warn_deprecated_method("HeadlessVisualizer", "visualize_trajectory_path()")
        return "headless/path"

    def clear_path(self) -> None:
        pass

    def add_box(self, center, size, color=(0.8, 0.2, 0.2, 0.7)) -> str:
        self._count += 1
        return f"headless/box_{self._count}"

    def add_sphere(self, center, radius, color=(0.2, 0.8, 0.2, 0.7)) -> str:
        self._count += 1
        return f"headless/sphere_{self._count}"

    def add_cylinder(self, center, radius, height, color=(0.2, 0.2, 0.8, 0.7)) -> str:
        self._count += 1
        return f"headless/cylinder_{self._count}"

    def add_marker(self, position, color=(1, 0, 0), size=0.05, lifetime=0) -> str:
        self._count += 1
        return f"headless/marker_{self._count}"

    def add_text(self, text, position, color=(1, 1, 1), size=1.5, lifetime=0) -> str:
        """Deprecated (removed in 2.0.0): use ``add_marker()`` for the dot, and ``print()`` for the label."""
        warn_deprecated_method("HeadlessVisualizer", "add_text()")
        self._count += 1
        return f"headless/text_{self._count}"

    def remove_body(self, path: str) -> None:
        pass

    def visualize_multi_planner_trajectories(
        self,
        planner_results: Dict,
        fk_func: Optional[Callable] = None,
        **_kwargs,
    ) -> Dict:
        return {name: [] for name, r in planner_results.items() if r.get("trajectory") is not None}

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()


def scene_scale(robot, q) -> np.ndarray:
    """Per-axis factors ``(sxy, sxy, sz)`` that move a scene built around the UR5's tool at ``q`` to
    where ``robot``'s tool is at the same ``q``: horizontal reach and height, each as a ratio."""
    from core.robot_model import UR5RobotModel

    ref, tool = UR5RobotModel().fk(q)[:3, 3], robot.fk(q)[:3, 3]
    horizontal = float(np.hypot(*tool[:2]) / np.hypot(*ref[:2]))
    return np.array([horizontal, horizontal, float(tool[2] / ref[2])])
