"""The notebooks' opt-in live 3D cell: it says why it can't run, and it is off in a default run (no viser, no server)."""

import json
import sys
from pathlib import Path

import pytest

from visualization import viser_visualizer as vv


class _Server:
    def get_port(self):
        return 8080


@pytest.fixture
def ipython(monkeypatch):
    """CI's test job has no IPython: a stand-in with the two names the viewer imports, which records what is shown."""
    import types

    class IFrame:
        def __init__(self, src, width, height):
            self.src, self.width, self.height = src, width, height

    shown = []
    display = types.ModuleType("IPython.display")
    display.IFrame, display.display = IFrame, shown.append
    package = types.ModuleType("IPython")
    package.display = display
    monkeypatch.setitem(sys.modules, "IPython", package)
    monkeypatch.setitem(sys.modules, "IPython.display", display)
    return shown


def _viewer(cls=vv.ViserVisualizer):
    """A viewer without a server behind it: notebook_url and notebook_view only need the address."""
    viewer = cls.__new__(cls)
    viewer._server, viewer._host, viewer._closed = _Server(), "127.0.0.1", False
    return viewer


NOTEBOOKS = Path(__file__).resolve().parents[1] / "notebooks"
LIVE = ["02_forward_kinematics", "03_ik_solutions", "04_collision_checking", "06_path_smoothing",
        "07_path_vs_trajectory", "09_ruckig_vs_toppra", "A5_bring_your_own_arm"]


def test_the_problem_is_one_line_naming_the_environment(monkeypatch):
    monkeypatch.setattr(vv, "VISER_AVAILABLE", True)
    assert vv.live_view_problem() is None
    monkeypatch.setattr(vv, "VISER_AVAILABLE", False)
    assert "pip install" in vv.live_view_problem() and "\n" not in vv.live_view_problem()
    monkeypatch.setitem(sys.modules, "google.colab", object())
    assert "Colab" in vv.live_view_problem()
    monkeypatch.delitem(sys.modules, "google.colab")
    monkeypatch.setattr(sys, "platform", "emscripten")
    assert "JupyterLite" in vv.live_view_problem()


@pytest.mark.parametrize("name", LIVE)
def test_each_live_cell_is_off_by_default_and_commits_no_viewer(name):
    cells = json.loads((NOTEBOOKS / f"{name}.ipynb").read_text())["cells"]
    live = [c for c in cells if c["cell_type"] == "code" and "LIVE_VIEW" in "".join(c["source"])]
    assert len(live) == 1, "one opt-in cell per notebook"
    source = "".join(live[0]["source"])
    assert "LIVE_VIEW = False" in source and "live_view_problem()" in source and "for_notebook(" in source
    assert "viser" not in source.split("if LIVE_VIEW")[0].replace("viser_visualizer", "").replace(".[notebooks,viser]", "")
    assert "IPython" not in source             # the browser build runs without it: the viewer's own method displays
    shown = json.dumps(live[0]["outputs"])
    assert "localhost" not in shown and "<iframe" not in shown and "text/html" not in shown


def test_notebook_view_is_an_iframe_to_the_viewer(ipython, monkeypatch, capsys):
    monkeypatch.delenv("JUPYTERHUB_SERVICE_PREFIX", raising=False)
    frame = _viewer().notebook_view(height=300)
    assert frame.src == "http://localhost:8080" and frame.height == 300
    assert "http://localhost:8080" in capsys.readouterr().out               # the open-in-a-tab fallback


def test_notebook_view_goes_through_the_hub_proxy_when_there_is_one(monkeypatch):
    monkeypatch.setenv("JUPYTERHUB_SERVICE_PREFIX", "/user/ada/")
    monkeypatch.setattr("importlib.util.find_spec", lambda name: object())
    assert _viewer().notebook_url() == "/user/ada/proxy/8080/"
    monkeypatch.setattr("importlib.util.find_spec", lambda name: None)       # a hub without jupyter-server-proxy
    assert _viewer().notebook_url() == "http://localhost:8080"


def test_for_notebook_closes_the_previous_viewer_and_opens_no_tab(monkeypatch):
    made = []

    class Fake(vv.ViserVisualizer):
        def __init__(self, **kwargs):
            made.append(kwargs)
            self._closed = False

        def close(self):
            self._closed = True

    monkeypatch.setattr(vv.ViserVisualizer, "_notebook_viewer", None)
    first = Fake.for_notebook(port=9000)
    second = Fake.for_notebook(port=9000)
    assert first._closed and not second._closed
    assert [m["open_browser"] for m in made] == [False, False]


def test_show_in_notebook_displays_the_iframe(ipython, monkeypatch):
    monkeypatch.delenv("JUPYTERHUB_SERVICE_PREFIX", raising=False)
    _viewer().show_in_notebook(height=200)
    assert [(f.src, f.height) for f in ipython] == [("http://localhost:8080", 200)]


def test_headless_has_the_notebook_methods(capsys):
    from visualization.scene import HeadlessVisualizer

    viz = HeadlessVisualizer.for_notebook(urdf_path="x", fk=None)
    assert viz.notebook_url() == viz.url and viz.notebook_view() is None and viz.show_in_notebook() is None
