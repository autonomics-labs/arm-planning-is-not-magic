"""The small robot interface used by planners, and its URDF-backed models: the UR5 and its e-series siblings."""

import math
from pathlib import Path
from typing import Protocol

import numpy as np

from core.kinematics.urdf_kinematics import URDFKinematics


def euclidean_distance(q1, q2) -> float:
    """Euclidean distance between two joint vectors, bit-for-bit the same on every machine.

    Plain Python floats on purpose. For a 1-D array, np.linalg.norm calls BLAS, which fuses
    the multiply-add on some CPUs (OpenBLAS on linux/arm64): the result moves by an ulp, and
    seeded planner runs then take different branches per platform. Here each square and each
    sum is rounded on its own, as in the browser port (web/src/core/planners.ts).
    """
    d = (np.asarray(q1, dtype=float) - np.asarray(q2, dtype=float)).tolist()
    return math.sqrt(sum(x * x for x in d))


def dot(q1, q2) -> float:
    """Dot product of two joint vectors, bit-for-bit the same on every machine (np.dot calls BLAS)."""
    a = np.asarray(q1, dtype=float).tolist()
    b = np.asarray(q2, dtype=float).tolist()
    return sum(x * y for x, y in zip(a, b))


class RobotModel(Protocol):
    """Structural interface: teaching examples need no inherited boilerplate."""

    @property
    def name(self) -> str: ...
    def dof(self) -> int: ...
    def joint_limits(self) -> tuple[np.ndarray, np.ndarray]: ...
    def fk(self, q: np.ndarray) -> np.ndarray: ...
    def link_positions(self, q: np.ndarray) -> np.ndarray: ...
    def in_collision(self, q: np.ndarray) -> bool: ...
    def distance(self, q1: np.ndarray, q2: np.ndarray) -> float: ...


class URDFRobotModel:
    """A robot arm read from its URDF: one geometry source for everything.

    FK, IK, limits, collision points and visualization share this parsed chain. Without ``tip_link`` the URDF must
    have the UR joint chain (six revolute joints in the UR layout, the closed-form IK's assumption):
    robots/ur5/ur5.urdf by default, or robots/ur3e/ and robots/ur10e/ (see ``ROBOTS``). With ``tip_link``, any serial
    chain of revolute joints to that link (``OTHER_ARMS``: the SO-101); IK is then numerical (``IKSolver``).
    Limits are the URDF limits; applications may choose narrower planning bounds
    separately. A model without a collision manager assumes free space.
    """

    def __init__(self, collision_manager=None, urdf_path=None, tip_link=None):
        self.kinematics = URDFKinematics(urdf_path, tip_link)
        self._collision_manager = collision_manager
        if tip_link is not None:                       # which link each chain capsule rides on, for this chain
            self.CAPSULE_LINKS = self.kinematics.capsule_links

    @property
    def name(self) -> str:
        """The URDF's robot name, written the way Universal Robots does: 'UR5', 'UR3e', 'UR10e'."""
        name = self.kinematics.robot_name or self.kinematics.urdf_path.stem    # a URDF may leave <robot name> out
        return "UR" + name[2:] if name.lower().startswith("ur") else name

    def dof(self) -> int:
        return len(self.kinematics.joints)

    def joint_limits(self) -> tuple[np.ndarray, np.ndarray]:
        """Return independent copies of the URDF lower and upper bounds."""
        return self.kinematics.joint_limits()

    @property
    def link_radii(self) -> np.ndarray:
        return self.kinematics.link_radii

    def fk(self, q: np.ndarray) -> np.ndarray:
        return self.kinematics.forward_kinematics(q)

    # Which link each chain capsule rides on, counting from the base (the elbow connector, capsule
    # 3, is part of the upper arm). The checker uses it to skip housing pairs that touch by design.
    # A non-UR chain sets its own (URDFKinematics.capsule_links).
    CAPSULE_LINKS = (0, 1, 2, 2, 3, 4, 5, 6)

    @property
    def housings(self) -> tuple[np.ndarray, np.ndarray]:
        """``(link numbers, radii)`` of the joint-housing capsules (see URDFKinematics.housings)."""
        names, radii = self.kinematics.housings
        order = list(self.kinematics.link_transforms(np.zeros(self.dof())))
        return np.array([order.index(name) for name in names], dtype=int), radii

    def capsule_segments(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """``(starts, ends)`` of all capsules: the 8 chain capsules, then the housings."""
        return self.kinematics.capsule_segments(q)

    def capsule_segments_batch(self, Q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """``capsule_segments`` for a (B, dof) batch: two (B, K, 3) arrays."""
        return self.kinematics.capsule_segments_batch(Q)

    def link_positions(self, q: np.ndarray) -> np.ndarray:
        """Nine points in chain order, including the upper-arm end and EE."""
        return self.kinematics.link_positions(q)

    def set_collision_manager(self, collision_manager):
        self._collision_manager = collision_manager

    def in_collision(self, q: np.ndarray) -> bool:
        return self._collision_manager.in_collision(q) if self._collision_manager is not None else False

    def distance(self, q1: np.ndarray, q2: np.ndarray) -> float:
        """Euclidean joint distance; limits define a bounded, unwrapped space."""
        return euclidean_distance(q1, q2)


class UR5RobotModel(URDFRobotModel):
    """The course's UR5: robots/ur5/ur5.urdf, or an edited copy of it passed as ``urdf_path``."""

    @property
    def name(self) -> str:
        return 'UR5'


_ROBOTS_DIR = Path(__file__).resolve().parents[1] / "robots"

# The arms the course ships, by command-line name. All three use the same UR joint chain, so the
# same closed-form IK, capsule checker and planners work on each; only the numbers change.
ROBOTS = {
    "ur5": _ROBOTS_DIR / "ur5" / "ur5.urdf",
    "ur3e": _ROBOTS_DIR / "ur3e" / "ur3e.urdf",
    "ur10e": _ROBOTS_DIR / "ur10e" / "ur10e.urdf",
}

# Arms of other shapes (#157): each one's URDF and the link its tool frame is on. The closed-form UR IK doesn't apply
# to them, and the demos' scenes are built for a UR arm, so they are not in ROBOTS.
OTHER_ARMS = {
    "so101": (_ROBOTS_DIR / "so101" / "so101.urdf", "gripper_frame_link"),
}


def robot_model(name: str = "ur5", collision_manager=None) -> URDFRobotModel:
    """The robot called ``name`` in ``ROBOTS`` ('ur5', 'ur3e' or 'ur10e'; any case, so ``robot_model(r.name)`` works)
    or in ``OTHER_ARMS`` ('so101')."""
    key = name.strip().lower()
    if key in OTHER_ARMS:
        urdf, tip = OTHER_ARMS[key]
        return URDFRobotModel(collision_manager=collision_manager, urdf_path=urdf, tip_link=tip)
    if key not in ROBOTS:
        raise ValueError(f"Unknown robot {name!r}: choose one of {', '.join([*ROBOTS, *OTHER_ARMS])}")
    cls = UR5RobotModel if key == "ur5" else URDFRobotModel
    return cls(collision_manager=collision_manager, urdf_path=ROBOTS[key])
