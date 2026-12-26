"""The 3D viewer (visualization/viser_visualizer.py), on a real viser server: no browser, no mocks.

The scene is checked through viser's own node properties: what the viewer would send to a browser.
"""

import re
import socket
import subprocess
import sys
import threading
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("viser")

from core.collision_manager import Box, Cylinder, Sphere  # noqa: E402
from core.robot_model import robot_model  # noqa: E402
from visualization.scene import HeadlessVisualizer, Scene, SceneObstacle  # noqa: E402
from visualization.viser_visualizer import TOOL_PATH_STEP, ViserVisualizer, pose_error  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
Q = np.array([0.3, -1.2, 1.4, -1.6, -1.5, 0.2])


def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _viewer(robot=None, **kwargs):
    robot = robot or robot_model("ur5")
    return ViserVisualizer(urdf_path=str(robot.kinematics.urdf_path), fk=robot.kinematics, open_browser=False,
                           port=_free_port(), **kwargs)


def _props(viz, name):
    return viz._handles[name]._impl.props


@pytest.fixture
def viz():
    with _viewer() as v:
        yield v


def test_pose_error_in_mm_and_degrees():
    T = np.eye(4)
    assert pose_error(T, T) == (0.0, 0.0)
    goal = np.eye(4)
    goal[:3, 3] = (0.003, 0.004, 0.0)                                   # 5 mm away
    c, s = np.cos(np.radians(30)), np.sin(np.radians(30))
    goal[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]                   # turned 30 degrees about z
    pos_mm, rot_deg = pose_error(T, goal)
    assert pos_mm == pytest.approx(5.0) and rot_deg == pytest.approx(30.0)


@pytest.mark.parametrize("name", ["ur5", "so101"])
def test_the_drawn_arm_is_our_kinematics(name):
    """Joints are matched to the URDF loader's by name: its order can differ from ours (the SO-101's is reversed),
    and a positional match would drive the wrong joints. The loader's tool link must sit where our FK puts it."""
    robot = robot_model(name)
    dof = len(robot.kinematics.joints)
    q = np.linspace(0.2, 0.6, dof) * np.where(np.arange(dof) % 2, -1, 1)
    with _viewer(robot) as v:
        v.set_joint_positions(q)
        urdf = v._urdf._urdf
        tip = getattr(robot.kinematics, "tip_link", None) or "ee_link"
        np.testing.assert_allclose(urdf.get_transform(tip, urdf.base_link), robot.fk(q), atol=1e-9)
        if name == "so101":
            assert v._loader_joints[:dof] != [j.name for j in robot.kinematics.joints]


def test_the_tcp_frame_follows_the_tool_and_the_base_offset():
    robot = robot_model("ur5")
    with _viewer(robot, base_position=(0.5, 0.0, 0.1)) as v:
        v.set_joint_positions(Q)
        expected = robot.fk(Q)[:3, 3] + (0.5, 0.0, 0.1)
        np.testing.assert_allclose(v._tcp.position, expected, atol=1e-9)


def test_wrong_number_of_joints_raises(viz):
    with pytest.raises(ValueError, match="Expected 6 joints"):
        viz.set_joint_positions(np.zeros(5))


def test_goal_readout_turns_green_only_within_tolerance(viz):
    goal = robot_model("ur5").fk(Q)
    viz.set_goal(goal)
    assert viz._badge.color == "gray" and "no" in viz._badge.label
    viz.set_joint_positions(Q)
    assert viz._badge.color == "green" and "yes" in viz._badge.label
    assert "position error: 0.0 mm" in viz._readout.content and "orientation error: 0.00°" in viz._readout.content
    viz.set_joint_positions(Q + 0.01)
    assert viz._badge.color == "gray"
    np.testing.assert_allclose(viz._handles["/goal"].position, goal[:3, 3])


def test_tool_path_of_two_waypoints_is_dense_and_exact(viz):
    """Between two waypoints the arm moves straight in JOINT space, a curve in Cartesian space. The drawn line
    must sample that curve: many points, each the FK of an interpolated configuration."""
    fk = robot_model("ur5").fk
    a = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
    b = np.array([1.57, -1.2, 1.2, -1.0, -1.2, 0.5])
    points = viz.tool_path(np.array([a, b]))
    n = int(np.ceil(np.linalg.norm(b - a) / TOOL_PATH_STEP))
    assert len(points) == n + 1 and n >= 50
    for k, point in enumerate(points):
        np.testing.assert_allclose(point, fk(a + (b - a) * k / n)[:3, 3], atol=1e-9)
    chord_mid = (fk(a)[:3, 3] + fk(b)[:3, 3]) / 2                   # the straight chord misses the swing
    assert np.linalg.norm(points[n // 2] - chord_mid) > 0.05


def test_visualize_path_draws_the_tool_path_and_marks_the_waypoints(viz):
    path = np.array([[0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
                     [0.8, -1.2, 1.2, -1.0, -1.2, 0.5],
                     [1.57, -1.57, 1.57, -1.57, -1.57, 0.0]])
    names = viz.visualize_path(path, show_waypoints=True)
    drawn = _props(viz, "/path/line").points                         # (M-1, 2, 3) segments
    tool = viz.tool_path(path)
    np.testing.assert_allclose(drawn[:, 0], tool[:-1], atol=1e-6)
    np.testing.assert_allclose(drawn[:, 1], tool[1:], atol=1e-6)
    assert sum(n.startswith("/path/waypoints/") for n in names) == len(path)
    viz.clear_path()
    assert not any(n.startswith("/path") for n in viz._handles)


def test_fk_func_may_return_a_position_or_a_matrix(viz):
    fk = robot_model("ur5").fk
    path = np.array([Q, Q + 0.1])
    by_matrix = viz.tool_path(path, fk_func=fk)
    by_tuple = viz.tool_path(path, fk_func=lambda q: (fk(q)[:3, 3], None))
    np.testing.assert_allclose(by_matrix, by_tuple)
    with pytest.raises(ValueError, match="fk_func"):
        viz.tool_path(path, fk_func=lambda q: (np.zeros(2), None))


def test_scene_draw_makes_one_node_per_obstacle_with_its_size_and_opacity(viz):
    scene = Scene(obstacles=[
        SceneObstacle(Box(center=(0.4, 0.0, 0.2), size=(0.1, 0.2, 0.3)), color=(1.0, 0.0, 0.0, 0.6)),
        SceneObstacle(Sphere(center=(0.0, 0.4, 0.3), radius=0.05), color=(0.0, 1.0, 0.0, 1.0)),
        SceneObstacle(Cylinder(center=(-0.4, 0.0, 0.2), radius=0.04, height=0.4), color=(0.0, 0.0, 1.0, 0.5)),
    ])
    names = scene.draw(viz)
    assert len(names) == 3 and len(set(names)) == 3
    box, sphere, cyl = (_props(viz, n) for n in names)
    assert tuple(box.dimensions) == pytest.approx((0.1, 0.2, 0.3)) and box.opacity == pytest.approx(0.6)
    assert sphere.radius == pytest.approx(0.05)
    assert (cyl.radius, cyl.height) == pytest.approx((0.04, 0.4))
    np.testing.assert_allclose(viz._handles[names[0]].position, (0.4, 0.0, 0.2))
    viz.remove_body(names[0])
    assert names[0] not in viz._handles


def test_multi_planner_paths_one_line_and_label_each(viz):
    results = {"RRT": {"trajectory": np.array([Q, Q + 0.2, Q + 0.4])},
               "PRM": {"trajectory": np.array([Q, Q - 0.2])},
               "failed": {"trajectory": None}}
    drawn = viz.visualize_multi_planner_trajectories(results)
    assert set(drawn) == {"RRT", "PRM"}
    assert [_props(viz, names[1]).text for names in drawn.values()] == ["RRT", "PRM"]
    assert set(HeadlessVisualizer().visualize_multi_planner_trajectories(results)) == set(drawn)


def test_headless_has_every_public_method_of_the_viewer():
    public = {n for n in dir(ViserVisualizer) if not n.startswith("_")} - {"tool_path"}
    assert public <= set(dir(HeadlessVisualizer)), public - set(dir(HeadlessVisualizer))


def test_trajectory_playback_poses_the_last_configuration_and_draws_a_trail(viz):
    traj = np.array([Q + 0.05 * k for k in range(5)])
    viz.visualize_trajectory(traj, real_time=False)
    np.testing.assert_allclose(viz._last_q, traj[-1])
    assert _props(viz, "/trail").points.shape == (4, 2, 3)
    with pytest.raises(ValueError, match="trajectory must be shape"):
        viz.visualize_trajectory(np.zeros((3, 5)))


def test_this_machine_only_by_default_and_a_busy_port_is_reported():
    with _viewer() as first:
        assert first._server.get_host() == "127.0.0.1"
        port = first._server.get_port()
        with ViserVisualizer(fk=robot_model("ur5").kinematics, open_browser=False, port=port) as second:
            assert second._server.get_port() != port and second.url.endswith(f":{second._server.get_port()}")


def test_close_frees_the_port_and_leaves_no_thread():
    before = set(threading.enumerate())
    v = _viewer()
    port = v._server.get_port()
    v.close()
    v.close()                                                        # a second close is harmless
    with socket.socket() as s:
        assert s.connect_ex(("127.0.0.1", port)) != 0
    assert not [t for t in set(threading.enumerate()) - before if t.is_alive()]


def test_only_the_viewer_module_imports_viser():
    pattern = re.compile(r"^\s*(import viser|from viser)", re.M)
    # The course's own folders, read from disk (git may refuse a checkout another user owns, as in CI's container).
    folders = ("core", "planners", "parameterization", "visualization", "demos", "tools", "exercises", "tests",
               "instructor", "robots", "notebooks", ".github")
    files = sorted(str(f.relative_to(ROOT)) for d in folders for f in (ROOT / d).rglob("*.py"))
    importers = [f for f in files if pattern.search((ROOT / f).read_text(encoding="utf-8"))]
    assert importers == ["visualization/viser_visualizer.py"], importers


def test_importing_the_packages_loads_nothing_heavy():
    code = ("import sys, warnings; warnings.simplefilter('error'); import core, visualization; "
            "import core.robot_model, visualization.scene; "
            "print(sorted(m for m in ('matplotlib', 'viser', 'scipy') if m in sys.modules))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True, cwd=ROOT)
    assert out.stdout.strip() == "[]"


def test_bundled_ur5_shows_universal_robots_meshes():
    from core.kinematics.urdf_kinematics import DEFAULT_URDF_PATH, urdf_visuals

    meshes = [v.filename for v in urdf_visuals(DEFAULT_URDF_PATH) if v.shape == "mesh"]
    assert len(meshes) == 7
    assert all((DEFAULT_URDF_PATH.parent / name).exists() for name in meshes)


def test_the_page_renders_and_requests_nothing_from_another_server():
    """docs/privacy.md's promise: the viewer's page loads only from the viewer itself. Needs Playwright's Chromium
    (skipped without it); WebGL runs in software (SwiftShader), so no GPU is needed."""
    sync_api = pytest.importorskip("playwright.sync_api")
    from urllib.parse import urlparse

    requests, errors = [], []
    with _viewer() as viz, sync_api.sync_playwright() as playwright:
        Scene(obstacles=[SceneObstacle(Box(center=(0.4, 0.0, 0.2), size=(0.1, 0.2, 0.3)))]).draw(viz)
        viz.visualize_path(np.array([Q, Q + 0.3]))
        viz.set_goal(robot_model("ur5").fk(Q + 0.3))
        try:
            browser = playwright.chromium.launch(args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
        except Exception as error:                                    # Chromium itself isn't installed
            pytest.skip(f"no Chromium for Playwright: {error}")
        try:
            page = browser.new_page(viewport={"width": 640, "height": 480})
            page.on("request", lambda r: requests.append(r.url))
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.goto(viz.url)
            page.wait_for_selector("canvas")
            page.wait_for_timeout(5000)
            pixels = page.screenshot()
        finally:
            browser.close()
    hosts = {urlparse(u).hostname for u in requests if not u.startswith(("data:", "blob:"))}
    assert hosts == {"localhost"}, hosts
    assert errors == []
    from io import BytesIO

    from PIL import Image
    assert len(Image.open(BytesIO(pixels)).convert("L").getcolors(1 << 16)) > 50   # a scene, not a blank page



def test_for_notebook_closes_the_previous_viewer_so_the_port_is_reused():
    robot = robot_model("ur5")
    kwargs = dict(urdf_path=str(robot.kinematics.urdf_path), fk=robot.kinematics, port=_free_port())
    first = ViserVisualizer.for_notebook(**kwargs)
    try:
        second = ViserVisualizer.for_notebook(**kwargs)
        assert first._closed and not second._closed
        assert second._server.get_port() == kwargs["port"]                  # not port + 1: the first one let go
    finally:
        second.close()
        ViserVisualizer._notebook_viewer = None
