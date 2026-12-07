"""Every name removed in 2.0.0 warns in 1.x, visibly, and says what to do instead.

Each deprecated use is written into a helper module that a script imports, then run in a fresh interpreter with
Python's DEFAULT warning filters. That is the case a DeprecationWarning would hide (it is only shown from
``__main__``), and the reason the course uses FutureWarning. Every warning must:
- be a FutureWarning, shown;
- point at the learner's own line (so the stack level is right);
- name the replacement and link the migration page.
"""

import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path

from core import _MODULE_OF as CORE_NAMES
from core._deprecation import MIGRATION_URL
from visualization import _MODULE_OF as VISUALIZATION_NAMES
from visualization.scene import DEPRECATED_METHODS

ROOT = Path(__file__).resolve().parents[1]

METHOD_ARGS = {"get_end_effector_pose()": "()", "visualize_trajectory_path()": "(np.zeros((2, 6)))",
               "add_text()": "('label', [0, 0, 0])"}   # arguments, so each call reaches the method body
POSE = "from core.pose_utils import IKSolver, make_transform, quaternion_to_rotation_matrix, rotation_matrix_to_quaternion, euler_to_rotation_matrix, transform_to_pose"  # noqa: E501
CASES = (
    [(f"from core import {name}", f"`from core import {name}`") for name in CORE_NAMES]
    + [(f"from visualization import {name}", f"`from visualization import {name}`") for name in VISUALIZATION_NAMES]
    + [
        ("quaternion_to_rotation_matrix([0, 0, 0, 1])", "quaternion_to_rotation_matrix"),
        ("rotation_matrix_to_quaternion(np.eye(3))", "rotation_matrix_to_quaternion"),
        ("euler_to_rotation_matrix(0.1, 0.2, 0.3)", "euler_to_rotation_matrix"),
        ("make_transform([0, 0, 0], [0, 0, 0, 1])", "make_transform(position, quaternion)"),
        ("make_transform([0, 0, 0], [0.1, 0.2, 0.3])", "make_transform(position, [roll, pitch, yaw])"),
        ("transform_to_pose(np.eye(4))", "transform_to_pose"),
        ("IKSolver(UR5RobotModel()).solve_from_position([0.4, 0.1, 0.3], np.eye(3))", "IKSolver.solve_from_position"),
        ("path_3d.plot_multi_planner_3d({}, None)", "visualization.path_3d.plot_multi_planner_3d"),
        ("path_3d.plot_multi_planner_grid({}, None)", "visualization.path_3d.plot_multi_planner_grid"),
        ("path_3d.plot_ee_components_over_time(None, None, None)", "visualization.path_3d.plot_ee_components_over_time"),
    ]
    + [(f"HeadlessVisualizer().{m[:-2]}{METHOD_ARGS[m]}", f"HeadlessVisualizer.{m}") for m in DEPRECATED_METHODS]
)
if importlib.util.find_spec("meshcat") is not None:      # the [meshcat] extra; a bare object is enough to warn
    CASES += [(f"MeshcatVisualizer.__new__(MeshcatVisualizer).{m[:-2]}{METHOD_ARGS[m]}", f"MeshcatVisualizer.{m}")
              for m in DEPRECATED_METHODS]


def test_every_deprecated_name_shows_a_future_warning_with_its_replacement_and_the_migration_page(tmp_path):
    lines = ["import numpy as np", "from core.robot_model import UR5RobotModel", POSE,
             "from visualization import path_3d", "from visualization.scene import HeadlessVisualizer",
             "from visualization.meshcat_visualizer import MeshcatVisualizer" if importlib.util.find_spec("meshcat") else "",
             ""]
    statement_lines = []
    for i, (statement, _) in enumerate(CASES):              # one function per case: an import binds only there
        lines.append(f"def case_{i}():")
        lines.append(f"    {statement}")                    # the deprecated use, in a module, not __main__
        statement_lines.append(len(lines))
    (tmp_path / "legacy.py").write_text("\n".join(lines) + "\n")
    (tmp_path / "main.py").write_text(
        "import legacy\n"
        f"for i in range({len(CASES)}):\n"
        "    try:\n        getattr(legacy, f'case_{i}')()\n    except Exception:\n"
        "        pass  # some calls fail after warning (dummy arguments)\n")
    env = {key: value for key, value in os.environ.items() if key != "PYTHONWARNINGS"}
    env.update(PYTHONPATH=os.pathsep.join([str(ROOT), str(tmp_path)]), MPLBACKEND="Agg")
    result = subprocess.run([sys.executable, "main.py"], cwd=tmp_path, env=env, capture_output=True, text=True,
                            timeout=120)
    warnings = re.findall(r"^(.*legacy\.py):(\d+): (\w+): (.*)$", result.stderr, re.M)
    for i, (statement, old) in enumerate(CASES):
        line = statement_lines[i]
        found = [w for w in warnings if int(w[1]) == line]
        assert found, f"no warning shown for `{statement}` (legacy.py line {line}):\n{result.stderr[-2000:]}"
        _, _, category, message = found[0]
        assert category == "FutureWarning", f"`{statement}` warned with {category}, which is hidden by default"
        assert old in message and "will be removed in 2.0.0; use " in message and MIGRATION_URL in message, message


def test_the_migration_page_exists_where_the_warnings_point():
    page = ROOT / "docs" / "migration-2.0.md"
    assert MIGRATION_URL.rstrip("/").endswith(page.stem)
    text = page.read_text()
    for name in list(CORE_NAMES) + list(VISUALIZATION_NAMES):
        assert f"`{name}`" in text, f"{name} is missing from docs/migration-2.0.md"
    for old in ("quaternion_to_rotation_matrix", "rotation_matrix_to_quaternion", "euler_to_rotation_matrix",
                "transform_to_pose", "solve_from_position", "plot_multi_planner_3d", "plot_multi_planner_grid",
                "plot_ee_components_over_time", *(m[:-2] for m in DEPRECATED_METHODS)):
        assert old in text, f"{old} is missing from docs/migration-2.0.md"
