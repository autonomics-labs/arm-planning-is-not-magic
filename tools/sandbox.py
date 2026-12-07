#!/usr/bin/env python3
"""Run a learner's code, which is untrusted code, in a throwaway Docker container.

    python tools/sandbox.py --image arm-planning-is-not-magic:latest --ro /path/to/course:/course \\
        --rw /tmp/work:/work -- python3 /work/run.py

Every tool that runs submitted code uses this one function (`run`): tools/validate_challenge.py for leaderboard
entries, and the instructor kit's grading. The container gets:

- no network (`--network none`): it can't send anything anywhere or fetch anything;
- a read-only root file system, read-only mounts for the course and the submission, and exactly one writable
  folder for its results (plus an in-memory /tmp): it can't change the course, the scorer or anything of yours;
- no Linux capabilities, no privilege escalation, your user and group ids (files it writes are yours, not root's);
- limits on memory, CPUs and processes (LIMITS), and a wall-clock timeout after which the container is removed.

The image is the course's own (`cd docker && docker compose build`, tagged arm-planning-is-not-magic:latest): it has
every dependency the course needs. The course itself is mounted from your checkout, so the code that judges the
submission is the copy you trust, not one baked into the image.
"""

import argparse
import os
import shutil
import subprocess
import sys
import uuid
from pathlib import Path

ENV_VAR = "SANDBOX_IMAGE"   # the image to use, if no --image/argument says otherwise
LIMITS = {"memory": "2g", "cpus": "2", "pids": 256}


def docker_command(image: str, argv: list, *, ro=(), rw=(), workdir="/work", env=None, name=None,
                   limits=LIMITS) -> list:
    """The `docker run` command line for `argv` in `image`. `ro` and `rw` are (host path, container path) pairs."""
    command = ["docker", "run", "--rm", "--network", "none", "--read-only", "--tmpfs", "/tmp:rw,size=256m",
               "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
               "--memory", str(limits["memory"]), "--cpus", str(limits["cpus"]), "--pids-limit", str(limits["pids"])]
    if hasattr(os, "getuid"):
        command += ["--user", f"{os.getuid()}:{os.getgid()}"]
    if name:
        command += ["--name", name]
    for host, container in ro:
        command += ["-v", f"{Path(host).resolve()}:{container}:ro"]
    for host, container in rw:
        command += ["-v", f"{Path(host).resolve()}:{container}"]
    for key, value in {"HOME": "/tmp", "MPLCONFIGDIR": "/tmp", **(env or {})}.items():
        command += ["-e", f"{key}={value}"]
    return command + ["-w", workdir, image, *argv]


def run(image: str, argv: list, *, timeout: int, **options) -> subprocess.CompletedProcess:
    """Run `argv` in a fresh container (see docker_command). On timeout the container is removed, then it raises."""
    if not shutil.which("docker"):
        raise RuntimeError("the sandbox needs Docker (docker run), and `docker` isn't on PATH")
    name = f"sandbox-{uuid.uuid4().hex[:12]}"
    command = docker_command(image, argv, name=name, **options)
    try:
        return subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        subprocess.run(["docker", "rm", "-f", name], capture_output=True)   # the CLI's exit doesn't stop the container
        raise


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
