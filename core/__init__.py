"""Core abstractions for robot arm motion planning.

This package provides the fundamental building blocks. Import them from their modules:
- core.robot_model: RobotModel (abstract interface for any robot arm), UR5RobotModel
- core.state_space: JointStateSpace (configuration space operations)
- core.collision_manager: CollisionManager, ShapeCollisionManager and the obstacle shapes
- core.kinematics: URDF forward kinematics and UR-family closed-form inverse kinematics

`from core import UR5RobotModel` and the other package-level names still work, but are deprecated since 1.1.0
and will be removed in 2.0.0.
"""

import importlib
import warnings

_MODULE_OF = {
    "RobotModel": "core.robot_model",
    "UR5RobotModel": "core.robot_model",
    "JointStateSpace": "core.state_space",
    "CollisionManager": "core.collision_manager",
    "CollisionShape": "core.collision_manager",
    "Box": "core.collision_manager",
    "Sphere": "core.collision_manager",
    "Cylinder": "core.collision_manager",
    "NullCollisionManager": "core.collision_manager",
    "ShapeCollisionManager": "core.collision_manager",
}


def __getattr__(name):
    """Deprecated package-level names: warn, then hand back the name from its module."""
    if name in _MODULE_OF:
        module = _MODULE_OF[name]
        warnings.warn(f"`from core import {name}` is deprecated and will be removed in 2.0.0; "
                      f"use `from {module} import {name}`.", DeprecationWarning, stacklevel=2)
        value = getattr(importlib.import_module(module), name)
        # Keep it, so this module's lookups stop coming here: `from core import X` looks a name up twice (once
        # to see whether X is a submodule), and the warning should show once.
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = list(_MODULE_OF)  # `from core import *` keeps working (with the warnings) until 2.0.0
