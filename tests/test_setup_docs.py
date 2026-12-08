"""Chapter 00's Windows and Docker routes: the commands it prints are the ones that work (#142)."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SETUP = (ROOT / "docs" / "00_setup.md").read_text(encoding="utf-8")


def section(title):
    start = SETUP.index(f"\n## {title}")
    end = SETUP.find("\n## ", start + 1)
    return SETUP[start:end]


def test_the_wsl_route_installs_venv_before_the_linux_steps():
    wsl = section("Windows")
    apt = re.search(r"sudo apt (?:update && sudo apt )?install -y ([^\n`]+)", wsl)
    assert apt, "the WSL steps should install Ubuntu's missing packages with apt"
    assert "python3-venv" in apt.group(1).split(), "stock Ubuntu's python3 has no venv module"
    assert wsl.index(apt.group(0)) < wsl.index("#install-linux-and-macos"), "install python3-venv before the venv step"
    assert "wsl --install" in wsl and "PowerShell" in wsl and "Ubuntu window" in wsl, "say which shell runs what"


def test_the_docker_route_is_the_makefiles_commands_without_make():
    makefile = (ROOT / "docker" / "Makefile").read_text(encoding="utf-8")
    recipe = {name: cmd for name, cmd in re.findall(r"^(\w+):\n\t(.+)$", makefile, re.M)}
    block = re.search(r"```bash\n(.*?)```", section("Docker (fallback)"), re.S).group(1)
    commands = [line.split("#")[0].strip() for line in block.splitlines()]
    assert [c for c in commands if c.startswith("docker")] == [recipe["build"], recipe["up"], recipe["shell"]]
    assert not any(c.startswith("make") for c in commands), "Windows has no make: lead with docker compose"


def test_the_docker_viewer_port_is_the_composes_host_port():
    compose = (ROOT / "docker" / "docker-compose.yml").read_text(encoding="utf-8")
    host, container = re.search(r'"127\.0\.0\.1:(\d+):(\d+)"', compose).groups()
    assert host == container == "8080" and "VISER_HOST=0.0.0.0" in compose   # the URL the demo prints is right
    assert f"http://localhost:{host}" in section("Docker (fallback)")


def test_every_docker_run_publishes_the_viewer_on_this_machine_only():
    """docs/privacy.md: the viewer is on 127.0.0.1. `-p 8080:8080` would publish it on every interface of the host."""
    files = [*ROOT.glob("*.md"), *(ROOT / "docs").rglob("*.md"), *(ROOT / "demos").glob("*.py"),
             *(ROOT / "docker").iterdir(), *(ROOT / "notebooks").glob("*.ipynb"), *(ROOT / "instructor").rglob("*.md")]
    published = [(f.name, p) for f in files if f.is_file() and f.name != "CHANGELOG.md"
                 for p in re.findall(r"-p\s+(\S*8080\S*)", f.read_text(encoding="utf-8"))]
    assert published, "no `docker run -p ...8080` found: update this test"
    assert all(p.startswith("127.0.0.1:") for _, p in published), published
