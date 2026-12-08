#!/usr/bin/env python3
"""Run a learner's code, which is untrusted code, in a throwaway Docker container.

    python tools/sandbox.py --image arm-planning-is-not-magic:latest --ro /path/to/course:/course \\
        --rw /tmp/work:/work -- python3 /work/run.py

Everything that runs submitted code uses this one function (`run`): the instructor kit's grading, and a
maintainer's by-hand re-score of a monthly challenge entry (MAINTAINING.md, section 2). The container gets:

- no network (`--network none`): it can't send anything anywhere or fetch anything;
- a read-only root file system and read-only mounts for the course and the submission: it can't change the course,
  the scorer or anything of yours. It can write only to in-memory, size-limited folders (/tmp, and `tmpfs`), plus any
  `rw` host folder a caller mounts. A challenge re-score mounts none: a host folder the code can write is one it can
  fill, or plant a symlink or FIFO in for the host to trip over, so results come back on stdout;
- no Linux capabilities, no privilege escalation, your user and group ids (files it writes are yours, not root's);
- limits on memory (no swap on top), CPUs and processes (LIMITS), on the output kept (OUTPUT_LIMIT), and a wall-clock
  timeout. The container is removed whenever `run` doesn't return normally (timeout, Ctrl-C, an error).

The image is the course's own (`cd docker && docker compose build`, tagged arm-planning-is-not-magic:latest): it has
every dependency the course needs. The course itself is mounted from your checkout, so the code that judges the
submission is the copy you trust, not one baked into the image.
"""

import argparse
import os
import shutil
import subprocess
import sys
import threading
import uuid
from pathlib import Path

ENV_VAR = "SANDBOX_IMAGE"   # the image to use, if no --image/argument says otherwise
LIMITS = {"memory": "2g", "cpus": "2", "pids": 256}
OUTPUT_LIMIT = 64 << 20     # bytes of stdout (and of stderr) kept from a run; the rest is read and dropped


def _mount_path(path: str) -> str:
    # `-v HOST:CONTAINER:ro` is split on ":", so a ":" in a path would change the mount (or its mode).
    if ":" in path or "," in path:
        raise ValueError(f"a sandbox mount path can't contain ':' or ',': {path!r}")
    return path


def docker_command(image: str, argv: list, *, ro=(), rw=(), tmpfs=(), workdir="/work", env=None, name=None,
                   limits=LIMITS) -> list:
    """The `docker run` command line for `argv` in `image`. `ro` and `rw` are (host path, container path) pairs;
    `tmpfs` are (container path, size) pairs: in-memory folders, writable and size-limited, unlike a host folder."""
    command = ["docker", "run", "--rm", "--network", "none", "--read-only", "--tmpfs", "/tmp:rw,size=256m",
               "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
               # --memory-swap equal to --memory: no swap on top, so the limit is the limit (else Docker allows 2x).
               "--memory", str(limits["memory"]), "--memory-swap", str(limits["memory"]),
               "--cpus", str(limits["cpus"]), "--pids-limit", str(limits["pids"])]
    if hasattr(os, "getuid"):
        command += ["--user", f"{os.getuid()}:{os.getgid()}"]
    if name:
        command += ["--name", name]
    for host, container in ro:
        command += ["-v", f"{_mount_path(str(Path(host).resolve()))}:{_mount_path(container)}:ro"]
    for host, container in rw:
        command += ["-v", f"{_mount_path(str(Path(host).resolve()))}:{_mount_path(container)}"]
    for container, size in tmpfs:
        command += ["--tmpfs", f"{_mount_path(container)}:rw,size={size},mode=1777"]   # writable by --user, like /tmp
    for key, value in {"HOME": "/tmp", "MPLCONFIGDIR": "/tmp", **(env or {})}.items():
        command += ["-e", f"{key}={value}"]
    return command + ["-w", workdir, image, *argv]


def _drain(stream, limit: int, into: list) -> None:
    """Read `stream` to its end, keeping at most `limit` bytes: a flood of output can't fill this process's memory."""
    kept = bytearray()
    while chunk := stream.read(1 << 16):
        if len(kept) < limit:
            kept += chunk[: limit - len(kept)]
    into.append(bytes(kept))


def run(image: str, argv: list, *, timeout: int, output_limit: int = OUTPUT_LIMIT, **options) -> subprocess.CompletedProcess:
    """Run `argv` in a fresh container (see docker_command) and return its exit code and (capped) output.

    The container is removed whenever this returns abnormally: a timeout, Ctrl-C, or any error. The docker CLI's
    exit doesn't stop a container. Inside, coreutils' `timeout` kills the command too, in case this process dies
    before it can clean up."""
    if not shutil.which("docker"):
        raise RuntimeError("the sandbox needs Docker (docker run), and `docker` isn't on PATH")
    name = f"sandbox-{uuid.uuid4().hex[:12]}"
    command = docker_command(image, ["timeout", "-s", "KILL", str(timeout), *argv], name=name, **options)
    proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    out, err = [], []
    readers = [threading.Thread(target=_drain, args=(proc.stdout, output_limit, out), daemon=True),
               threading.Thread(target=_drain, args=(proc.stderr, output_limit, err), daemon=True)]
    for reader in readers:
        reader.start()
    try:
        proc.wait(timeout=timeout + 5)          # the in-container timeout fires first; 5 s for the CLI to exit
        for reader in readers:
            reader.join()
    except BaseException:                       # TimeoutExpired, KeyboardInterrupt, anything: no container left behind
        subprocess.run(["docker", "rm", "-f", name], capture_output=True)
        proc.kill()
        raise
    decode = lambda parts: (parts[0] if parts else b"").decode("utf-8", "replace")  # noqa: E731
    return subprocess.CompletedProcess(command, proc.returncode, decode(out), decode(err))


def _mount(text: str):
    host, sep, container = text.rpartition(":")
    if not sep or not host or not container.startswith("/"):
        raise argparse.ArgumentTypeError(f"{text!r}: expected HOST_PATH:/container/path")
    return host, container


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--image", default=os.environ.get(ENV_VAR), help=f"Docker image (default: ${ENV_VAR})")
    parser.add_argument("--ro", type=_mount, action="append", default=[], help="HOST:/path mounted read-only")
    parser.add_argument("--rw", type=_mount, action="append", default=[], help="HOST:/path mounted writable")
    parser.add_argument("--workdir", default="/work")
    parser.add_argument("--timeout", type=int, default=600)
    parser.add_argument("command", nargs=argparse.REMAINDER, help="-- then the command to run in the container")
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not args.image or not command:
        parser.error(f"needs --image (or ${ENV_VAR}) and a command after --")
    done = run(args.image, command, timeout=args.timeout, ro=args.ro, rw=args.rw, workdir=args.workdir)
    sys.stdout.write(done.stdout)
    sys.stderr.write(done.stderr)
    return done.returncode


if __name__ == "__main__":
    raise SystemExit(main())
