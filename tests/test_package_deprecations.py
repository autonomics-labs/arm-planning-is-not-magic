"""The package-level re-exports of `core` are deprecated in 1.1.0 (removed in 2.0.0): they still work, but warn."""

import subprocess
import sys
import warnings

import numpy as np
import pytest


def test_core_names_still_work_but_are_deprecated(monkeypatch):
    import core
    from core import collision_manager, robot_model, state_space

    for name in ("UR5RobotModel", "JointStateSpace", "ShapeCollisionManager", "Box"):
        monkeypatch.delitem(core.__dict__, name, raising=False)  # forget a value an earlier access kept
    for name, module in [("UR5RobotModel", robot_model), ("JointStateSpace", state_space),
                         ("ShapeCollisionManager", collision_manager), ("Box", collision_manager)]:
        with pytest.warns(DeprecationWarning, match=f"from {module.__name__} import {name}"):
            assert getattr(core, name) is getattr(module, name)


def test_unknown_names_still_raise_attribute_error():
    import core
    import visualization

    for package in (core, visualization):
        with pytest.raises(AttributeError):
            package.no_such_name  # noqa: B018


def test_importing_the_packages_loads_nothing_heavy_and_warns_nothing():
    code = ("import sys, warnings; warnings.simplefilter('error'); import core, visualization; "
            "import core.robot_model, visualization.scene; "
            "print(sorted(m for m in ('matplotlib', 'meshcat', 'scipy') if m in sys.modules))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert out.stdout.strip() == "[]"


def test_from_import_warns_once():
    code = ("import warnings; warnings.simplefilter('always'); "
            "from core import Box; from visualization import Scene")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True)
    assert out.stderr.count("DeprecationWarning") == 2  # one for core.Box, one for visualization.Scene


FK = lambda q: np.eye(4)  # noqa: E731
PATH_3D_CALLS = {
    "plot_multi_planner_3d": ({}, FK),
    "plot_multi_planner_grid": ({}, FK),
    "plot_ee_components_over_time": (np.linspace(0, 1, 3), np.zeros((3, 6)), FK),
}


@pytest.mark.parametrize("name", sorted(PATH_3D_CALLS))
def test_unused_path_3d_plots_are_deprecated(name):
    """Each warns first, naming 2.0.0 and a replacement (the dummy arguments may then fail: not what's tested)."""
    from visualization import path_3d

    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        try:
            getattr(path_3d, name)(*PATH_3D_CALLS[name], show=False)
        except Exception:
            pass
    messages = [str(w.message) for w in caught if issubclass(w.category, DeprecationWarning)]
    assert any(f"path_3d.{name} is deprecated and will be removed in 2.0.0" in m for m in messages)
