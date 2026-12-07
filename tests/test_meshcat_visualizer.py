"""Tests for MeshcatVisualizer helpers (no real meshcat server needed)."""
from unittest.mock import MagicMock, patch

import numpy as np
import pytest

from core.kinematics.urdf_kinematics import Visual

meshcat = pytest.importorskip("meshcat", reason="meshcat not installed")


def test_hex_color_white():
    from visualization.meshcat_visualizer import _rgba_to_hex
    assert _rgba_to_hex([1.0, 1.0, 1.0, 1.0]) == 0xFFFFFF


def test_hex_color_red():
    from visualization.meshcat_visualizer import _rgba_to_hex
    assert _rgba_to_hex([1.0, 0.0, 0.0, 1.0]) == 0xFF0000


def test_hex_color_blue():
    from visualization.meshcat_visualizer import _rgba_to_hex
    assert _rgba_to_hex([0.0, 0.0, 1.0, 1.0]) == 0x0000FF


def test_hex_color_mixed():
    from visualization.meshcat_visualizer import _rgba_to_hex
    result = _rgba_to_hex([0.5, 0.25, 0.0, 1.0])
    assert result == (int(0.5 * 255) << 16) | (int(0.25 * 255) << 8) | 0


def test_cylinder_alignment_matrix_shape():
    from visualization.meshcat_visualizer import _cylinder_align
    R = _cylinder_align()
    assert R.shape == (4, 4)
    assert np.allclose(R[3], [0, 0, 0, 1])


def test_cylinder_alignment_rotates_y_to_z():
    """meshcat Cylinder is Y-aligned; URDF expects Z-aligned. Rotation maps Y→Z."""
    from visualization.meshcat_visualizer import _cylinder_align
    R = _cylinder_align()
    y_axis = np.array([0, 1, 0, 0])
    rotated = R @ y_axis
    assert np.allclose(rotated[:3], [0, 0, 1], atol=1e-10)



@pytest.fixture
def mock_viz():
    """MeshcatVisualizer with the meshcat server and the URDF mocked out."""
    with patch('visualization.meshcat_visualizer.meshcat') as mc, \
         patch('visualization.meshcat_visualizer.urdf_visuals', return_value=_mock_visuals()):

        mock_server = MagicMock()
        mc.Visualizer.return_value = mock_server

        from visualization.meshcat_visualizer import MeshcatVisualizer
        viz = MeshcatVisualizer(urdf_path="fake.urdf", open_browser=False)
        yield viz, mock_server


def _mock_visuals():
    """A red cylinder on base_link and an uncoloured box (link default colour) on shoulder_link."""
    return [
        Visual("base_link", "cylinder", np.eye(4), rgba=(0.8, 0.2, 0.2, 1.0), radius=0.05, length=0.2),
        Visual("shoulder_link", "box", np.eye(4), size=(0.1, 0.1, 0.4)),
    ]


def test_init_sets_geometry_for_each_link(mock_viz):
    _, mock_server = mock_viz
    assert mock_server.__getitem__.call_count >= 2


def test_init_opens_no_browser_when_false(mock_viz):
    _, mock_server = mock_viz
    mock_server.open.assert_not_called()


def test_set_joint_positions_calls_set_transform(mock_viz):
    viz, mock_server = mock_viz
    q = np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.1])
    viz.set_joint_positions(q)
    assert mock_server.__getitem__.return_value.set_transform.called


def test_set_joint_positions_wrong_dof_raises(mock_viz):
    viz, _ = mock_viz
    with pytest.raises(ValueError, match="Expected 6 joints"):
        viz.set_joint_positions(np.zeros(3))


def test_visualize_configuration_calls_set_joint_positions(mock_viz):
    viz, _ = mock_viz
    viz.visualize_configuration(np.zeros(6), duration=0.0)


def test_visualize_trajectory_calls_set_joint_positions(mock_viz):
    viz, mock_server = mock_viz
    trajectory = np.zeros((5, 6))
    trajectory[:, 0] = np.linspace(0, 0.5, 5)
    viz.visualize_trajectory(trajectory, real_time=False, show_ee_trail=False)


def test_visualize_trajectory_with_trail_sets_line(mock_viz):
    viz, mock_server = mock_viz
    trajectory = np.zeros((5, 6))
    viz.visualize_trajectory(trajectory, real_time=False, show_ee_trail=True)
    calls = [str(c) for c in mock_server.__getitem__.call_args_list]
    assert any("trail" in c for c in calls)


def test_visualize_trajectory_time_stamps_shape(mock_viz):
    viz, _ = mock_viz
    trajectory = np.zeros((4, 6))
    time_stamps = np.linspace(0, 1, 4)
    viz.visualize_trajectory(trajectory, time_stamps=time_stamps, real_time=False)


def test_visualize_path_sets_line_object(mock_viz):
    viz, mock_server = mock_viz
    path = np.zeros((5, 6))
    path[:, 0] = np.linspace(0, 0.3, 5)

    def fake_fk(q):
        pos = np.array([q[0] * 0.5, 0.0, 0.5])
        return pos, np.eye(3)

    viz.visualize_path(path, fk_func=fake_fk)
    calls = [str(c) for c in mock_server.__getitem__.call_args_list]
    assert any("path" in c for c in calls)


def test_clear_path_deletes_path_subtree(mock_viz):
    viz, mock_server = mock_viz
    viz.clear_path()
    mock_server.__getitem__.return_value.delete.assert_called()


def test_visualize_trajectory_path_samples_correctly(mock_viz):
    viz, mock_server = mock_viz
    traj = np.zeros((20, 6))

    def fake_fk(q):
        return np.zeros(3), np.eye(3)

    with pytest.warns(DeprecationWarning, match="visualize_path"):
        viz.visualize_trajectory_path(traj, fk_func=fake_fk, sample_every=5)


def test_deprecated_methods_warn_but_still_work(mock_viz):
    """Deprecated in 1.1.0, removed in 2.0.0: each still works and names its replacement."""
    viz, _ = mock_viz
    with pytest.warns(DeprecationWarning, match="forward kinematics"):
        position, rotation = viz.get_end_effector_pose()
    assert position.shape == (3,) and rotation.shape == (3, 3)
    with pytest.warns(DeprecationWarning, match="add_marker"):
        assert "text" in viz.add_text("start", (0.0, 0.0, 0.5))


def test_add_box_returns_path_string(mock_viz):
    viz, mock_server = mock_viz
    path = viz.add_box(center=(0.5, 0.0, 0.3), size=(0.1, 0.1, 0.1))
    assert isinstance(path, str)
    assert "box" in path


def test_add_sphere_returns_path_string(mock_viz):
    viz, mock_server = mock_viz
    path = viz.add_sphere(center=(0.3, 0.1, 0.4), radius=0.05)
    assert isinstance(path, str)
    assert "sphere" in path


def test_add_cylinder_returns_path_string(mock_viz):
    viz, mock_server = mock_viz
    path = viz.add_cylinder(center=(0.2, 0.2, 0.2), radius=0.04, height=0.3)
    assert isinstance(path, str)
    assert "cylinder" in path


def test_remove_body_calls_delete(mock_viz):
    viz, mock_server = mock_viz
    path = viz.add_box(center=(0, 0, 0), size=(0.1, 0.1, 0.1))
    viz.remove_body(path)
    mock_server.__getitem__.return_value.delete.assert_called()


def test_add_marker_returns_path_string(mock_viz):
    viz, mock_server = mock_viz
    path = viz.add_marker(position=(0.3, 0.3, 0.3))
    assert isinstance(path, str)
    assert "marker" in path


def test_add_multiple_boxes_unique_paths(mock_viz):
    viz, _ = mock_viz
    p1 = viz.add_box((0, 0, 0), (0.1, 0.1, 0.1))
    p2 = viz.add_box((1, 0, 0), (0.1, 0.1, 0.1))
    assert p1 != p2


def test_visualize_multi_planner_draws_one_line_per_planner(mock_viz):
    viz, mock_server = mock_viz

    def fake_fk(q):
        return np.array([q[0] * 0.3, 0.0, 0.4]), np.eye(3)

    planner_results = {
        "RRT": {"trajectory": np.zeros((5, 6))},
        "PRM": {"trajectory": np.ones((5, 6)) * 0.1},
        "Failed": {"trajectory": None},
    }
    result = viz.visualize_multi_planner_trajectories(
        planner_results, fk_func=fake_fk, show_labels=False
    )
    assert "RRT" in result
    assert "PRM" in result
    assert "Failed" not in result


def test_close_disconnects(mock_viz):
    viz, mock_server = mock_viz
    viz.close()


def test_context_manager(mock_viz):
    viz, mock_server = mock_viz
    with viz:
        pass


def test_meshcat_available_flag_exported():
    from visualization.meshcat_visualizer import MESHCAT_AVAILABLE
    assert isinstance(MESHCAT_AVAILABLE, bool)


def test_package_level_names_still_work_but_are_deprecated():
    """`from visualization import X` keeps working until 2.0.0, with a DeprecationWarning naming the module."""
    import visualization
    from visualization import meshcat_visualizer, scene, trajectory_plots

    for name in ("MeshcatVisualizer", "Scene", "plot_joint_trajectory", "MESHCAT_AVAILABLE"):
        visualization.__dict__.pop(name, None)  # forget a value an earlier access kept

    for name, module in [("MeshcatVisualizer", meshcat_visualizer), ("Scene", scene),
                         ("plot_joint_trajectory", trajectory_plots)]:
        with pytest.warns(DeprecationWarning, match=f"from {module.__name__} import {name}"):
            assert getattr(visualization, name) is getattr(module, name)
    with pytest.warns(DeprecationWarning):
        assert isinstance(visualization.MESHCAT_AVAILABLE, bool)


def test_real_meshcat_server_terminates_on_close():
    """Starting and closing MeshcatVisualizer must reap its zmqserver subprocess."""
    import os

    from visualization.meshcat_visualizer import MeshcatVisualizer

    with MeshcatVisualizer(open_browser=False) as viz:
        proc = viz._viz.window.server_proc
        assert proc is not None and proc.poll() is None

    assert proc.poll() is not None
    with pytest.raises(ProcessLookupError):
        os.kill(proc.pid, 0)


def test_real_meshcat_server_terminates_on_sigint():
    """Ctrl+C (SIGINT) during an interactive Meshcat script must not orphan zmqserver."""
    import os
    import signal
    import subprocess
    import sys
    import time

    script = (
        "import time\n"
        "from visualization.meshcat_visualizer import MeshcatVisualizer\n"
        "with MeshcatVisualizer(open_browser=False) as viz:\n"
        "    print('SERVER_PID', viz._viz.window.server_proc.pid, flush=True)\n"
        "    time.sleep(20)\n"
    )
    parent = subprocess.Popen(
        [sys.executable, "-c", script],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    server_pid = None
    try:
        for line in parent.stdout:
            if line.startswith("SERVER_PID "):
                server_pid = int(line.split()[1])
                break
        assert server_pid is not None
        parent.send_signal(signal.SIGINT)
        parent.wait(timeout=20)  # ~0.3 s normally; generous for a machine busy with other test runs
    finally:
        if parent.poll() is None:  # the test is failing: clean up without orphaning the server either
            parent.kill()
            parent.wait(timeout=5)
            if server_pid is not None:
                try:
                    os.kill(server_pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    # Give OS a moment to finalize process reaping.
    for _ in range(20):
        try:
            os.kill(server_pid, 0)
        except ProcessLookupError:
            break
        time.sleep(0.05)
    with pytest.raises(ProcessLookupError):
        os.kill(server_pid, 0)


# ---------------------------------------------------------------------------
# The drawn path must be the path the tool really takes (lead review of PR #65)
# ---------------------------------------------------------------------------

def _ur5_fk():
    from core.robot_model import UR5RobotModel
    fk = UR5RobotModel().kinematics
    return lambda q: (fk.forward_kinematics(q)[:3, 3], None)


def test_tool_path_of_two_waypoints_is_dense_and_exact(mock_viz):
    """Between two waypoints the arm moves straight in JOINT space, a curve in Cartesian space.
    The drawn line must sample that curve: many points, each the FK of an interpolated config."""
    from visualization.meshcat_visualizer import TOOL_PATH_STEP

    viz, _ = mock_viz
    fk = _ur5_fk()
    a = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
    b = np.array([1.57, -1.2, 1.2, -1.0, -1.2, 0.5])
    points = viz.tool_path(np.array([a, b]), fk_func=fk)

    n = int(np.ceil(np.linalg.norm(b - a) / TOOL_PATH_STEP))
    assert len(points) == n + 1 and n >= 50
    for k, point in enumerate(points):
        np.testing.assert_allclose(point, fk(a + (b - a) * k / n)[0], atol=1e-12)
    # The straight Cartesian chord between the end points is NOT the tool path: it misses the
    # middle of the swing by many centimetres.
    chord_mid = (fk(a)[0] + fk(b)[0]) / 2
    assert np.linalg.norm(points[n // 2] - chord_mid) > 0.05


def test_visualize_path_draws_the_dense_tool_path_and_marks_real_waypoints(mock_viz):
    viz, mock_server = mock_viz
    fk = _ur5_fk()
    path = np.array([[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
                     [0.8, -1.2, 1.2, -1.0, -1.2, 0.5],
                     [1.57, -1.57, 1.57, -1.57, -1.57, 0.0]])
    viz.visualize_path(path, fk_func=fk, show_waypoints=True)

    line_calls = [c for c in mock_server.__getitem__.return_value.set_object.call_args_list
                  if type(c.args[0]).__name__ == "Line"]
    drawn = line_calls[-1].args[0].geometry.position.T              # (M, 3) points sent to meshcat
    np.testing.assert_allclose(drawn, viz.tool_path(path, fk_func=fk), atol=1e-6)
    assert len(drawn) > 10 * len(path)
    waypoint_markers = [p for p in viz._path_object_paths if p.startswith("path/waypoints/")]
    assert len(waypoint_markers) == len(path)


def _mesh_geom(filename):
    return Visual("link", "mesh", np.eye(4), filename=filename)


def test_mesh_visuals_load_dae_and_stl_relative_to_the_urdf(mock_viz, tmp_path):
    viz, _ = mock_viz
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "link.dae").write_text("<COLLADA/>")
    (tmp_path / "meshes" / "link.stl").write_bytes(b"solid link\nendsolid link\n")
    viz._urdf_dir = tmp_path

    dae = viz._urdf_geom_to_meshcat(_mesh_geom("meshes/link.dae"))
    stl = viz._urdf_geom_to_meshcat(_mesh_geom("meshes/link.stl"))
    assert (dae.mesh_format, dae.contents) == ("dae", "<COLLADA/>")
    assert stl.mesh_format == "stl"
    assert viz._urdf_geom_to_meshcat(_mesh_geom("meshes/link.obj")) is None  # unsupported format
    assert viz._urdf_geom_to_meshcat(_mesh_geom("meshes/missing.dae")) is None  # no crash, no geometry


def test_bundled_ur5_shows_universal_robots_meshes():
    from core.kinematics.urdf_kinematics import DEFAULT_URDF_PATH, urdf_visuals

    meshes = [v.filename for v in urdf_visuals(DEFAULT_URDF_PATH) if v.shape == "mesh"]
    assert len(meshes) == 7
    assert all((DEFAULT_URDF_PATH.parent / name).exists() for name in meshes)
