"""A meshcat server must never outlive the Python process that started it.

meshcat runs zmqserver in its own session and only stops it on a clean interpreter exit, so a
SIGKILL, a timeout, a closed terminal or a crash used to leave it running under launchd/init.
MeshcatVisualizer now pairs each server with a watchdog process that stops it once its parent dies.
"""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

pytest.importorskip("meshcat", reason="meshcat not installed")

REPO_ROOT = Path(__file__).resolve().parents[1]

_PARENT_SCRIPT = (
    "import time\n"
    "from visualization.meshcat_visualizer import MeshcatVisualizer\n"
    "viz = MeshcatVisualizer(open_browser=False)\n"
    "print('PIDS', viz._viz.window.server_proc.pid, viz._watchdog.pid, flush=True)\n"
    "time.sleep(60)\n"
)


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def _gone_within(pid: int, seconds: float) -> bool:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if not _alive(pid):
            return True
        time.sleep(0.05)
    return not _alive(pid)


@pytest.mark.parametrize("sig", [signal.SIGKILL, signal.SIGHUP], ids=["SIGKILL", "SIGHUP"])
def test_server_dies_with_its_parent(sig):
    """Kill the visualizer's process without any cleanup: the server must be gone within seconds."""
    parent = subprocess.Popen(
        [sys.executable, "-c", _PARENT_SCRIPT],
        cwd=REPO_ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    server_pid = watchdog_pid = None
    try:
        for line in parent.stdout:
            if line.startswith("PIDS "):
                server_pid, watchdog_pid = (int(x) for x in line.split()[1:])
                break
        assert server_pid is not None, "visualizer never started"
        parent.send_signal(sig)  # SIGKILL: no atexit; SIGHUP: a closed terminal, no atexit either
        parent.wait(timeout=10)
        assert _gone_within(server_pid, 5.0), f"zmqserver {server_pid} outlived its parent"
        assert _gone_within(watchdog_pid, 5.0), f"watchdog {watchdog_pid} outlived the server"
    finally:
        if parent.poll() is None:
            parent.kill()
            parent.wait(timeout=5)
        for pid in (server_pid, watchdog_pid):  # never let a failing test leak a server itself
            if pid is not None and _alive(pid):
                os.kill(pid, signal.SIGKILL)


def test_close_stops_server_and_watchdog():
    """A clean close() stops the server and reaps the watchdog (no zombie, no stray process)."""
    from visualization.meshcat_visualizer import MeshcatVisualizer

    with MeshcatVisualizer(open_browser=False) as viz:
        server, watchdog = viz._viz.window.server_proc, viz._watchdog
        assert watchdog is not None and watchdog.poll() is None
    assert server.poll() is not None
    assert watchdog.poll() is not None


def test_no_watchdog_without_an_owned_server():
    """Connecting to someone else's server (zmq_url=...) or a test double starts no watchdog."""
    from visualization.meshcat_visualizer import _start_server_watchdog

    assert _start_server_watchdog(None) is None
    assert _start_server_watchdog(Mock(pid=12345)) is None
