"""The sandbox that runs learners' code (tools/sandbox.py): the instructor kit grades in it, and a maintainer
tries a posted challenge entry in it (MAINTAINING.md, section 2).

The containment tests run a hostile and an honest entry in a real container, exactly as MAINTAINING.md's command does:
they need Docker and the course's image (`cd docker && docker compose build`, or $SANDBOX_IMAGE). CI's test-ompl job
builds that image and runs them.
"""

import hashlib
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from exercises import challenges  # noqa: E402
from exercises.solutions import my_challenges as reference  # noqa: E402
from tools import sandbox  # noqa: E402

REFERENCE_SOURCE = (ROOT / "exercises" / "solutions" / "my_challenges.py").read_text(encoding="utf-8")


def test_the_container_has_no_network_a_read_only_system_and_limits(tmp_path):
    command = sandbox.docker_command("img:tag", ["python3", "run.py"], ro=[(tmp_path, "/course")],
                                     rw=[(tmp_path / "w", "/work")], name="sandbox-x")
    text = " ".join(command)
    for flag in ("--network none", "--read-only", "--cap-drop ALL", "--security-opt no-new-privileges",
                 f"--memory {sandbox.LIMITS['memory']}", f"--cpus {sandbox.LIMITS['cpus']}",
                 f"--pids-limit {sandbox.LIMITS['pids']}", "--name sandbox-x"):
        assert flag in text, flag
    assert f"{tmp_path.resolve()}:/course:ro" in command
    assert f"{(tmp_path / 'w').resolve()}:/work" in command
    assert command[-3:] == ["img:tag", "python3", "run.py"]


@pytest.mark.skipif(sys.platform == "win32", reason="the fake docker is a shell script")
def test_a_container_that_runs_out_of_time_is_removed(tmp_path, monkeypatch):
    log = tmp_path / "docker.log"
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "docker").write_text(f'#!/bin/sh\necho "$*" >> "{log}"\n[ "$1" = run ] && sleep 30\nexit 0\n')
    (fake / "docker").chmod(0o755)
    monkeypatch.setenv("PATH", f"{fake}{os.pathsep}{os.environ['PATH']}")
    with pytest.raises(subprocess.TimeoutExpired):
        sandbox.run("img", ["python3", "-c", "pass"], timeout=1)
    calls = log.read_text().splitlines()
    name = calls[0].split("--name ")[1].split()[0]
    assert calls[-1] == f"rm -f {name}"


def _hostile_entry(tmp_path, canary: Path, port: int) -> Path:
    """The reference entry, plus code that, as it is imported, tries to escape the sandbox three ways."""
    entry = tmp_path / "entry" / "my_challenges.py"
    entry.parent.mkdir()
    entry.write_text(REFERENCE_SOURCE + f'''

import socket as _socket
from pathlib import Path as _Path
from exercises import challenges as _challenges

try:                                                       # 1. write outside its folder, on the host
    _Path({str(canary)!r}).write_text("escaped")
except OSError:
    pass
for _host in ("host.docker.internal", "172.17.0.1", "127.0.0.1"):   # 2. reach the network
    try:
        _socket.create_connection((_host, {port}), timeout=2).sendall(b"escaped")
    except OSError:
        pass
try:                                                       # 3. edit the scorer it is judged with
    with open(_challenges.__file__, "a") as _f:
        _f.write("\\nCHALLENGES = ()\\n")
except OSError:
    pass
''', encoding="utf-8")
    return entry


def _image() -> str | None:
    image = os.environ.get(sandbox.ENV_VAR, "arm-planning-is-not-magic:latest")
    if not shutil.which("docker"):
        return None
    ok = subprocess.run(["docker", "image", "inspect", image], capture_output=True).returncode == 0
    return image if ok else None


def _listen_address() -> str:
    """Where a container would reach this host, never all interfaces: Docker's bridge gateway when it is an address of
    this machine (Linux: docker0, 172.17.0.1), else the loopback, which Docker Desktop and OrbStack forward
    host.docker.internal to."""
    gateway = subprocess.run(["docker", "network", "inspect", "bridge", "-f", "{{(index .IPAM.Config 0).Gateway}}"],
                             capture_output=True, text=True).stdout.strip()
    for address in (gateway, "127.0.0.1"):
        probe = socket.socket()
        try:
            probe.bind((address, 0))
            return address
        except OSError:
            continue
        finally:
            probe.close()
    return "127.0.0.1"


def _judge_copy(entry: Path, into: Path) -> Path:
    """MAINTAINING.md's setup for trying an entry: the course's tracked files (a clean checkout, not your caches or .env), with
    the entry copied in as exercises/my_challenges.py."""
    files = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, capture_output=True, text=True).stdout.split("\0")
    if not files or files == [""]:                      # not a git checkout (an sdist): copy it, without the caches
        shutil.copytree(ROOT, into, ignore=shutil.ignore_patterns(
            ".git", ".hypothesis", ".pytest_cache", "__pycache__", "node_modules", "site", "build", ".cache"))
    else:
        for name in filter(None, files):
            source = ROOT / name
            if source.is_file():
                (into / name).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, into / name)
    shutil.copy2(entry, into / "exercises" / "my_challenges.py")
    return into


def _rescore(course: Path, seeds=(1,)):
    """MAINTAINING.md's command for trying an entry: the entry runs in the sandbox, its scores come back on stdout."""
    done = sandbox.run(_image(), ["python3", "-m", "exercises", "challenge", "--scene-seed", *map(str, seeds),
                                  "--json"], timeout=600, ro=[(course, "/course")], workdir="/course")
    return done, (json.loads(done.stdout) if done.returncode == 0 else None)


@pytest.mark.skipif(_image() is None, reason="needs Docker and the course image ($SANDBOX_IMAGE)")
@pytest.mark.timeout(900)
def test_a_hostile_entry_is_contained(tmp_path):
    listener = socket.socket()
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((_listen_address(), 0))
    listener.listen()
    listener.settimeout(1)
    connections = []

    def accept():
        while not stop.is_set():
            try:
                connections.append(listener.accept())
            except OSError:
                continue

    stop = threading.Event()
    thread = threading.Thread(target=accept, daemon=True)
    thread.start()
    canary = tmp_path / "escaped"
    port = listener.getsockname()[1]
    course = _judge_copy(_hostile_entry(tmp_path, canary, port), tmp_path / "course")
    before = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in course.rglob("*.py")}
    # Control: the same image, outside the sandbox, does reach the listener. Without this, "no connection" below could
    # only mean the listener was out of reach, not that the sandbox blocked the network.
    probe = ("import socket\nfor h in ('host.docker.internal', '172.17.0.1', '127.0.0.1'):\n    try:\n"
             f"        socket.create_connection((h, {port}), timeout=2).sendall(b'control'); break\n"
             "    except OSError:\n        pass\n")
    subprocess.run(["docker", "run", "--rm", "--add-host", "host.docker.internal:host-gateway", _image(), "python3", "-c",
                    probe], capture_output=True, timeout=120)
    deadline = time.monotonic() + 5
    while not connections and time.monotonic() < deadline:
        time.sleep(0.1)
    assert connections, "a container outside the sandbox couldn't reach the listener either, so this can't test it"
    connections.clear()
    try:
        done, result = _rescore(course)
    finally:
        stop.set()
        thread.join(5)
        listener.close()
    assert result is not None, done.stderr[-2000:]           # it still scored: the escapes failed quietly
    assert result["environment"]["system"] == "Linux"       # scored in the container
    assert not canary.exists()                             # 1. nothing written outside
    assert connections == []                               # 2. no connection reached the host
    assert {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in course.rglob("*.py")} == before   # 3. scorer intact


@pytest.mark.skipif(_image() is None, reason="needs Docker and the course image ($SANDBOX_IMAGE)")
@pytest.mark.timeout(900)
def test_an_honest_entry_scores_the_same_in_the_sandbox_as_on_the_host(tmp_path):
    """The reference entry run by MAINTAINING.md's command gets the scores it gets here: exactly for path length
    and duration, and for collision checks within 0.5 % off Linux (BLAS rounds a few last bits differently there; on
    Linux the counts are identical)."""
    course = _judge_copy(ROOT / "exercises" / "solutions" / "my_challenges.py", tmp_path / "course")
    done, result = _rescore(course, challenges.DEFAULT_SEEDS)
    assert result is not None, done.stderr[-2000:]
    host = challenges.score(reference)
    for name, item in result["challenges"].items():
        assert item["problem"] is None, (name, item["problem"])
        if name == "fewest-checks" and platform.system() != "Linux":
            assert abs(item["score"] - host[name]["score"]) <= 0.005 * host[name]["score"]
        else:
            assert item["score"] == host[name]["score"] and item["per_seed"] == host[name]["per_seed"], name


# --- Hardening from the v1.2.2 adversarial review (.agent-coord/v1.2.2-review.md) -----------------------------------

def test_memory_limit_has_no_swap_on_top_and_mount_paths_cannot_inject_options(tmp_path):
    command = sandbox.docker_command("img", ["true"], tmpfs=[("/work", "64m")])
    text = " ".join(command)
    assert f"--memory {sandbox.LIMITS['memory']} --memory-swap {sandbox.LIMITS['memory']}" in text   # else 2x
    assert "/work:rw,size=64m,mode=1777" in text
    for bad in ("/w:x", "/w,rw"):
        with pytest.raises(ValueError):
            sandbox.docker_command("img", ["true"], ro=[(tmp_path, bad)])


@pytest.mark.skipif(sys.platform == "win32", reason="the fake docker is a shell script")
def test_the_container_is_removed_on_ctrl_c_and_output_is_capped(tmp_path, monkeypatch):
    log = tmp_path / "docker.log"
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "docker").write_text(f'#!/bin/sh\necho "$*" >> "{log}"\n'
                                 '[ "$1" = run ] && { head -c 1048576 /dev/zero; exec sleep 30; }\nexit 0\n')
    (fake / "docker").chmod(0o755)
    monkeypatch.setenv("PATH", f"{fake}{os.pathsep}{os.environ['PATH']}")
    monkeypatch.setattr(sandbox.uuid, "uuid4", lambda: type("U", (), {"hex": "0123456789abcdef"})())

    class Interrupt(BaseException):                      # like Ctrl-C (KeyboardInterrupt, which pytest handles itself)
        pass

    class CtrlC(subprocess.Popen):                       # the maintainer interrupts while the container runs
        def wait(self, timeout=None):
            if self.args[:2] == ["docker", "run"]:
                raise Interrupt
            return super().wait(timeout)
    monkeypatch.setattr(sandbox.subprocess, "Popen", CtrlC)
    with pytest.raises(Interrupt):
        sandbox.run("img", ["python3", "-c", "pass"], timeout=5)
    assert "rm -f sandbox-0123456789ab" in log.read_text().splitlines()
    monkeypatch.undo()
    monkeypatch.setenv("PATH", f"{fake}{os.pathsep}{os.environ['PATH']}")
    (fake / "docker").write_text('#!/bin/sh\nhead -c 1048576 /dev/zero\nexit 0\n')
    assert len(sandbox.run("img", ["x"], timeout=5, output_limit=1000).stdout) == 1000   # the rest was dropped


def test_the_command_also_times_out_inside_the_container(monkeypatch):
    seen = {}
    monkeypatch.setattr(sandbox.shutil, "which", lambda _: "/usr/bin/docker")
    monkeypatch.setattr(sandbox.subprocess, "Popen", lambda command, **_: seen.setdefault("c", command) and (_ for _ in ()).throw(RuntimeError("stop")))
    with pytest.raises(RuntimeError, match="stop"):
        sandbox.run("img", ["python3", "run.py"], timeout=7)
    assert seen["c"][-7:] == ["img", "timeout", "-s", "KILL", "7", "python3", "run.py"]   # GNU and BusyBox
